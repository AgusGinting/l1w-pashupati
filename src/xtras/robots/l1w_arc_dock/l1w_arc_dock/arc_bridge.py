#!/usr/bin/env python3
"""l1w_arc_bridge: the single owner of the vendor ARC topics (/arc/*).

Runs in the vendor ROS environment (RMW zenoh, ROS_DOMAIN_ID=24) and exposes
dock / undock / stop / status to Pashupati over UDP JSON on localhost, because
Pashupati runs on a different RMW and domain and cannot see /arc/* directly.

Charging itself is done by arc_platform on the Firefly: when ARC reaches
CHARGING it sends DOG_LYING_DOWN to the dock. This bridge never touches the
dock serial port or the dog_task UDP port; control right (roamer) is the
caller's job (l1w_driver).

  req: {"cmd": "dock"|"undock"|"stop"|"status", "seq": N}
  rep: {"ok", "seq", "phase", "arc_state", "arc_state_id", "dock_state",
        "charging", "error", "age", "reason"}

--mode sdk (the "pile" mode): the vendor arc_state_machine and
charging_alignment_server are disabled and Pashupati's docking_node drives the
robot in SDK control. The bridge then owns /arc/arc_state (10 Hz, STANDBY unless
powering the dock) and /arc/perception_mode_cmd, so that apriltag_localization
publishes /arc/perception_dock_pose and arc_platform powers the dock:

  req: {"cmd": "perception", "on": bool} | "power_on" | "power_off" | "stop" | "status"
  rep: {"ok", "seq", "reason", "mode": "sdk", "online", "dock_state", "power",
        "error", "arc_state_published", "perception": {...} | null}
"""
import argparse
import json
import os
import signal
import socket
import threading
import time

ARC_STATES = {
    0: 'STANDBY', 1: 'CALIBRATION', 2: 'RTH_INITIAL', 3: 'RTH_NAVIGATION',
    4: 'DOCK_ALIGN_COARSE', 5: 'DOCK_ALIGN_FINE', 6: 'DOCK_CONTACT',
    7: 'CHARGING', 8: 'CHARGED_EXIT', 9: 'UNDOCK_RESET', 10: 'SUCCESS',
    11: 'FAILURE_SAFE', 12: 'FAILURE_CONTACT', 13: 'PASSIVE',
}
DOCK_STATES = {0: 'STANDBY', 1: 'CONTACT', 2: 'CHARGING', 3: 'FAILURE',
               4: 'FINISHED', 5: 'PASSIVE'}
CMD_START, CMD_STOP = 2, 5
SEC_COARSE, SEC_CHARGED_EXIT = 4, 5
DOCKING, UNDOCKING = {4, 5, 6}, {8, 9}
FAILED = {11, 12}
STALE_S = 1.0          # arc_state comes at 10 Hz; older than this = ARC not running
START_TIMEOUT_S = 8.0  # ARC waits 3 s before COARSE; give zenoh discovery margin
# A normal post-failure back-off takes ~25 s; ARC can also loop CHARGED_EXIT (30 s timeout)
# <-> FAILURE_CONTACT when the robot is no longer on the dock. Stop it after that.
FAILING_TIMEOUT_S = 45.0

# ---- SDK ("pile") mode -------------------------------------------------------------
SDK_ONLY_CMDS = ('perception', 'power_on', 'power_off')
ARC_STANDBY, ARC_DOCK_CONTACT, ARC_CHARGING, ARC_CHARGED_EXIT = 0, 6, 7, 8
DOCK_CONTACT, DOCK_CHARGING = 1, 2
DOCK_OFF = (0, 4, 5)            # STANDBY, FINISHED, PASSIVE: the dock is not powering
CONTACT_TIMEOUT_S = 10.0        # arc_platform checks the negative electrode in DOCK_CONTACT
POWER_TIMEOUT_S = 10.0          # ...and powers the pins on the switch to CHARGING
OFF_TIMEOUT_S = 8.0
LOST_AFTER_S = 3.0              # dock out of CHARGING this long while on: charging lost
DOCK_STALE_S = 2.0
POSE_FRESH_S = 0.5
PERCEPTION_OFF_REPEATS = 5      # STANDBY sent this many times when perception is switched off
POWERING = ('contact_wait', 'on_wait', 'on', 'lost')


def next_phase(phase, op, arc_id):
    """Phase after seeing arc_id while running op ('dock'|'undock'|None).

    Terminal phases (charging, done, failed) latch until the next command,
    so a caller polling late still sees how the last operation ended.
    'failing' is not terminal: after a failure ARC backs the robot off the dock
    by itself (FAILURE_SAFE -> CHARGED_EXIT -> UNDOCK_RESET), and the caller must
    not take control back before ARC is in STANDBY/PASSIVE again.
    """
    if phase == 'failing':
        return 'failed' if arc_id in (0, 13) else 'failing'
    if arc_id in FAILED:
        return 'failing' if op else phase
    if phase == 'starting':
        # ARC sits in STANDBY for its transition delay after START (3 s to COARSE,
        # 1 s to CHARGED_EXIT): still STANDBY here means "not started yet", not failed.
        if op == 'dock':
            return 'charging' if arc_id == 7 else 'docking' if arc_id in DOCKING else phase
        if op == 'undock':
            return 'done' if arc_id == 10 else 'undocking' if arc_id in UNDOCKING else phase
        return phase
    if op == 'dock':
        if arc_id == 7:
            return 'charging'
        if arc_id in DOCKING:
            return 'docking'
        # Back in STANDBY/PASSIVE without reaching CHARGING: the run ended badly.
        if arc_id in (0, 13) and phase == 'docking':
            return 'failed'
        return phase
    if op == 'undock':
        if arc_id in UNDOCKING:
            return 'undocking'
        if arc_id == 10 or (arc_id in (0, 13) and phase == 'undocking'):
            return 'done'
        return phase
    if arc_id == 7:  # charging without a command from us (e.g. after a restart)
        return 'charging'
    return phase


class Bridge:
    def __init__(self, node, msgs):
        self.node, self.m = node, msgs
        self.lock = threading.Lock()
        self.arc_id, self.arc_t, self.arc_err = None, 0.0, ''
        self.dock_id = None
        self.op, self.phase, self.error = None, 'idle', ''
        self.failing_t = 0.0
        self.pub = node.create_publisher(msgs.StartArc, '/arc/start_arc', 10)
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(msgs.ArcState, '/arc/arc_state', self.on_arc, be)
        node.create_subscription(msgs.DockState, '/arc/dock_state', self.on_dock, be)

    def on_arc(self, msg):
        err = ','.join(i.description for i in msg.status_items if i.description)
        stop = False
        with self.lock:
            now = time.monotonic()
            self.arc_id, self.arc_t = msg.state, now
            if err:
                self.arc_err = err
            new = next_phase(self.phase, self.op, msg.state)
            if new == 'failing' and self.phase != 'failing':
                self.error = self.arc_err or ARC_STATES.get(msg.state, str(msg.state))
                self.failing_t = now
            elif new == 'failing' and now - self.failing_t > FAILING_TIMEOUT_S:
                new, stop = 'failed', True
                self.error += ' (ARC tidak kembali STANDBY, dihentikan)'
            if new in ('done', 'failed'):
                self.op = None
            self.phase = new
        if stop:
            self.publish(CMD_STOP)

    def on_dock(self, msg):
        with self.lock:
            self.dock_id = msg.state

    def publish(self, cmd, sec=0):
        m = self.m.StartArc()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.cmd, m.secondary_cmd, m.tag_id = cmd, sec, 0
        self.pub.publish(m)

    def start(self, op, sec, allowed):
        """Publish START until ARC leaves its current state or we time out."""
        with self.lock:
            if self.arc_id is None or time.monotonic() - self.arc_t > STALE_S:
                return False, 'ARC_OFFLINE no /arc/arc_state'
            if self.arc_id not in allowed:
                return False, f'BUSY arc_state={ARC_STATES.get(self.arc_id)}'
            self.op, self.error, self.arc_err = op, '', ''
            self.phase = 'starting'
        deadline = time.monotonic() + START_TIMEOUT_S
        while time.monotonic() < deadline:
            self.publish(CMD_START, sec)
            time.sleep(0.5)
            with self.lock:
                if self.phase != 'starting':   # ARC left STANDBY (or failed): accepted
                    return True, ''
        with self.lock:
            self.op, self.phase, self.error = None, 'failed', 'START_TIMEOUT'
        return False, 'START_TIMEOUT ARC did not react'

    def handle(self, req):
        cmd = req.get('cmd')
        ok, reason = True, ''
        if cmd in SDK_ONLY_CMDS:
            return self.status(req.get('seq'), False, 'WRONG_MODE arc')
        if cmd == 'dock':
            ok, reason = self.start('dock', SEC_COARSE, allowed={0})
        elif cmd == 'undock':
            # From CHARGING (normal) or STANDBY while sitting on the dock.
            ok, reason = self.start('undock', SEC_CHARGED_EXIT, allowed={0, 7})
        elif cmd == 'stop':
            for _ in range(3):
                self.publish(CMD_STOP)
                time.sleep(0.1)
            with self.lock:
                self.op, self.phase = None, 'idle'
        elif cmd != 'status':
            ok, reason = False, f'UNKNOWN_CMD {cmd!r}'
        return self.status(req.get('seq'), ok, reason)

    def status(self, seq=None, ok=True, reason=''):
        with self.lock:
            age = time.monotonic() - self.arc_t if self.arc_t else None
            return {
                'ok': ok, 'seq': seq, 'reason': reason, 'phase': self.phase,
                'arc_state': ARC_STATES.get(self.arc_id, 'UNKNOWN'),
                'arc_state_id': self.arc_id,
                'dock_state': DOCK_STATES.get(self.dock_id, 'UNKNOWN'),
                'charging': self.dock_id == 2,
                'error': self.error,
                'op': self.op,
                'age': round(age, 2) if age is not None else None,
                'online': age is not None and age < STALE_S,
            }


class PowerSequence:
    """Which ARC state to publish so arc_platform powers / unpowers the dock. Pure.

    arc_platform (Firefly) reacts to /arc/arc_state: in DOCK_CONTACT it checks the
    negative electrode and reports dock CONTACT; on the switch to CHARGING it sends
    DOG_LYING_DOWN over BLE and reports dock CHARGING once the pins are live; in
    CHARGED_EXIT it reports FINISHED and powers off; back in STANDBY it goes passive.
    """

    def __init__(self, contact_timeout=CONTACT_TIMEOUT_S, power_timeout=POWER_TIMEOUT_S,
                 off_timeout=OFF_TIMEOUT_S, lost_after=LOST_AFTER_S):
        self.contact_timeout, self.power_timeout = contact_timeout, power_timeout
        self.off_timeout, self.lost_after = off_timeout, lost_after
        self.power, self.error, self.arc = 'off', '', ARC_STANDBY
        self.t0 = 0.0
        self.left_t = None          # when the dock left CHARGING while on

    def request_on(self, now, blocked=''):
        """Start powering the dock; refused while blocked (e.g. ARC still running)."""
        if blocked:
            return False, blocked
        if self.power in POWERING:
            return True, f'already {self.power}'
        self.power, self.error, self.arc, self.t0 = 'contact_wait', '', ARC_DOCK_CONTACT, now
        self.left_t = None
        return True, ''

    def request_off(self, now):
        if self.power in ('off', 'error') and self.arc == ARC_STANDBY:
            return True, f'already {self.power}'
        self.power, self.arc, self.t0 = 'off_wait', ARC_CHARGED_EXIT, now
        return True, ''

    def abort(self, error):
        """Back to STANDBY at once (another /arc/arc_state publisher appeared)."""
        if self.power in POWERING + ('off_wait',):
            self.power = 'error'
        self.error, self.arc = error, ARC_STANDBY

    def step(self, now, dock):
        """Advance with the latest dock state (None: unknown or stale)."""
        p = self.power
        if p == 'contact_wait':
            if dock in (DOCK_CONTACT, DOCK_CHARGING):
                self.power, self.arc, self.t0 = 'on_wait', ARC_CHARGING, now
            elif now - self.t0 > self.contact_timeout:
                self.power, self.error, self.arc = 'error', 'NO_CONTACT', ARC_STANDBY
        elif p == 'on_wait':
            if dock == DOCK_CHARGING:
                self.power, self.left_t = 'on', None
            elif now - self.t0 > self.power_timeout:
                self.power, self.error, self.arc = 'error', 'NO_POWER', ARC_STANDBY
        elif p in ('on', 'lost'):
            # Keep CHARGING either way: dropping it would make arc_platform go passive.
            if dock == DOCK_CHARGING:
                self.power, self.left_t = 'on', None
            else:
                self.left_t = self.left_t if self.left_t is not None else now
                if now - self.left_t > self.lost_after:
                    self.power = 'lost'
        elif p == 'off_wait':
            if dock in DOCK_OFF:
                self.power, self.arc = 'off', ARC_STANDBY
            elif now - self.t0 > self.off_timeout:
                self.power, self.error, self.arc = 'off', 'DOCK_DID_NOT_FINISH', ARC_STANDBY
        else:
            self.arc = ARC_STANDBY
        return self.arc, self.power, self.error


class SdkCore:
    """SDK-mode state and the UDP protocol, without ROS (the node feeds it)."""

    def __init__(self, contact_timeout=CONTACT_TIMEOUT_S, power_timeout=POWER_TIMEOUT_S):
        self.lock = threading.Lock()
        self.seq = PowerSequence(contact_timeout, power_timeout)
        self.dock_id, self.dock_t = None, None
        self.pose, self.pose_t = None, None       # latest perception sample
        self.perception_on = False
        self.perception_off_left = 0
        self.checked = False                       # publisher count looked at once
        self.conflict = False                      # another /arc/arc_state publisher
        self.arc_published = None

    # ---- inputs (ROS callbacks / timers) ----
    def on_dock(self, state, now):
        with self.lock:
            self.dock_id, self.dock_t = state, now

    def on_pose(self, pose, now):
        with self.lock:
            self.pose, self.pose_t = pose, now

    def set_publishers(self, count):
        """count includes our own publisher: more than one means arc_state_machine runs."""
        with self.lock:
            self.checked = True
            self.conflict = count > 1
            if self.conflict:
                self.seq.abort('ARC_STATE_MACHINE_RUNNING')

    def dock_fresh(self, now):
        return self.dock_t is not None and now - self.dock_t < DOCK_STALE_S

    def tick_arc(self, now):
        """ARC state to publish now, or None (not checked yet, or another publisher owns it:
        publishing over a running ARC would make arc_platform drop a real charge)."""
        with self.lock:
            dock = self.dock_id if self.dock_fresh(now) else None
            arc, _, _ = self.seq.step(now, dock)
            if not self.checked or self.conflict:
                return None
            self.arc_published = arc
            return arc

    def tick_perception(self):
        """Perception mode to publish now (1 RUNNING, 0 STANDBY) or None."""
        with self.lock:
            if self.perception_on:
                return 1
            if self.perception_off_left > 0:
                self.perception_off_left -= 1
                return 0
            return None

    # ---- protocol ----
    def handle(self, req, now):
        cmd = req.get('cmd')
        ok, reason = True, ''
        with self.lock:
            if cmd == 'perception':
                on = req.get('on')
                if not isinstance(on, bool):
                    ok, reason = False, 'BAD_REQUEST "on" must be true or false'
                else:
                    self._set_perception(on)
            elif cmd == 'power_on':
                blocked = ('ARC_STATE_MACHINE_RUNNING' if self.conflict
                           else 'NOT_READY publisher check pending' if not self.checked else '')
                ok, reason = self.seq.request_on(now, blocked)
            elif cmd == 'power_off':
                ok, reason = self.seq.request_off(now)
            elif cmd == 'stop':
                ok, reason = self.seq.request_off(now)
                self._set_perception(False)
            elif cmd in ('dock', 'undock'):
                ok, reason = False, 'WRONG_MODE sdk'
            elif cmd != 'status':
                ok, reason = False, f'UNKNOWN_CMD {cmd!r}'
        return self.status(req.get('seq'), ok, reason, now)

    def _set_perception(self, on):
        if self.perception_on and not on:
            self.perception_off_left = PERCEPTION_OFF_REPEATS
        self.perception_on = on

    def status(self, seq, ok, reason, now):
        with self.lock:
            perception = None
            if self.pose is not None:
                age = now - self.pose_t
                perception = dict(self.pose, on=self.perception_on, age=round(age, 3),
                                  fresh=self.perception_on and age < POSE_FRESH_S)
            elif self.perception_on:
                perception = {'on': True, 'fresh': False, 'age': None, 'frame': None,
                              'tag_id': None, 'confidence': None, 'stamp_ns': None,
                              'pose': None}
            return {
                'ok': ok, 'seq': seq, 'reason': reason, 'mode': 'sdk',
                'online': self.dock_fresh(now),
                'dock_state': DOCK_STATES.get(self.dock_id, 'UNKNOWN'),
                'power': self.seq.power,
                'error': self.seq.error,
                'arc_state_published': self.arc_published,
                'perception': perception,
            }


def pose_dict(msg):
    """DockPoseStamped -> the 'perception' fields of the status reply."""
    p, q = msg.current_pose.position, msg.current_pose.orientation
    st = msg.header.stamp
    return {
        'frame': msg.header.frame_id, 'tag_id': int(msg.tag_id),
        'confidence': float(msg.confidence),
        'stamp_ns': int(st.sec) * 1_000_000_000 + int(st.nanosec),
        'pose': {'x': p.x, 'y': p.y, 'z': p.z, 'qx': q.x, 'qy': q.y, 'qz': q.z, 'qw': q.w},
    }


class SdkBridge:
    """ROS side of SDK mode: publishes /arc/arc_state and /arc/perception_mode_cmd."""

    def __init__(self, node, msgs, core):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.node, self.m, self.core = node, msgs, core
        be = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
        self.arc_pub = node.create_publisher(msgs.ArcState, '/arc/arc_state', be)
        self.perc_pub = node.create_publisher(msgs.ArcModuleCmd, '/arc/perception_mode_cmd', be)
        node.create_subscription(msgs.DockState, '/arc/dock_state',
                                 lambda m: core.on_dock(m.state, time.monotonic()), be)
        node.create_subscription(msgs.DockPoseStamped, '/arc/perception_dock_pose',
                                 lambda m: core.on_pose(pose_dict(m), time.monotonic()), be)
        node.create_timer(0.1, self.tick_arc)
        node.create_timer(0.05, self.tick_perception)
        node.create_timer(2.0, self.check_publishers)
        self.check_publishers()

    def check_publishers(self):
        n = self.node.count_publishers('/arc/arc_state')
        was = self.core.conflict
        self.core.set_publishers(n)
        if self.core.conflict and not was:
            self.node.get_logger().error(
                f'{n} publishers on /arc/arc_state: arc_state_machine still runs; '
                'not publishing (switch with dock_mode.sh sdk)')

    def tick_arc(self):
        arc = self.core.tick_arc(time.monotonic())
        if arc is None:
            return
        m = self.m.ArcState()
        m.stamp = self.node.get_clock().now().to_msg()
        m.state, m.tag_id = arc, 0
        self.arc_pub.publish(m)

    def tick_perception(self):
        mode = self.core.tick_perception()
        if mode is None:
            return
        m = self.m.ArcModuleCmd()
        m.stamp = self.node.get_clock().now().to_msg()
        m.tag_id, m.mode = 0, mode
        self.perc_pub.publish(m)

    def handle(self, req):
        return self.core.handle(req, time.monotonic())


def serve(bridge, bind, port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((bind, port))
    while True:
        data, addr = sock.recvfrom(4096)
        try:
            req = json.loads(data)
            if not isinstance(req, dict):
                raise ValueError('request must be a JSON object')
        except ValueError as e:
            rep = {'ok': False, 'reason': f'BAD_REQUEST {e}'}
        else:
            # dock/undock block up to START_TIMEOUT_S; run them off the socket
            # thread so status polls keep getting answered meanwhile.
            if req.get('cmd') in ('dock', 'undock'):
                threading.Thread(target=lambda r=req, a=addr: sock.sendto(
                    json.dumps(bridge.handle(r)).encode(), a), daemon=True).start()
                continue
            rep = bridge.handle(req)
        sock.sendto(json.dumps(rep).encode(), addr)


def self_test():
    # Regression 21:34: ARC stays in STANDBY ~3 s after START; that is not a failure.
    s = 'starting'
    for _ in range(30):
        s = next_phase(s, 'dock', 0)
    assert s == 'starting'
    assert next_phase(s, 'dock', 4) == 'docking'
    assert next_phase('starting', 'dock', 11) == 'failing'
    u = next_phase('starting', 'undock', 0); assert u == 'starting'   # 1 s CHARGED_EXIT delay
    assert next_phase(u, 'undock', 8) == 'undocking'
    assert next_phase('starting', 'undock', 10) == 'done'
    p = next_phase('idle', 'dock', 4); assert p == 'docking'
    p = next_phase(p, 'dock', 5); assert p == 'docking'
    assert next_phase(p, 'dock', 7) == 'charging'
    f = next_phase(p, 'dock', 11); assert f == 'failing'
    assert next_phase(f, 'dock', 8) == 'failing'             # ARC backing off by itself
    assert next_phase(f, 'dock', 9) == 'failing'
    assert next_phase(f, 'dock', 13) == 'failed'             # back to PASSIVE/STANDBY
    assert next_phase('docking', 'dock', 0) == 'failed'
    assert next_phase('idle', 'dock', 0) == 'idle'          # before ARC reacts
    assert next_phase('charging', 'undock', 8) == 'undocking'
    assert next_phase('undocking', 'undock', 10) == 'done'
    assert next_phase('undocking', 'undock', 12) == 'failing'
    assert next_phase('done', None, 0) == 'done'             # latched
    assert next_phase('idle', None, 7) == 'charging'
    print('self-test ok')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bind', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=47220)
    ap.add_argument('--mode', choices=('arc', 'sdk'), default='arc',
                    help='arc: drive the vendor ARC; sdk: own /arc/arc_state for arc_platform')
    ap.add_argument('--contact-timeout', type=float, default=CONTACT_TIMEOUT_S)
    ap.add_argument('--power-timeout', type=float, default=POWER_TIMEOUT_S)
    ap.add_argument('--self-test', action='store_true')
    a = ap.parse_args()
    if a.self_test:
        return self_test()
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from robots_dog_msgs import msg as msgs
    rclpy.init()
    # rclpy's own SIGTERM handler does not wake spin() under rmw_zenoh, so systemd stop
    # would hang until SIGKILL; the bridge keeps no state, exiting at once is safe.
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: os._exit(0))
    node = rclpy.create_node('l1w_arc_bridge')
    if a.mode == 'sdk':
        bridge = SdkBridge(node, msgs, SdkCore(a.contact_timeout, a.power_timeout))
    else:
        bridge = Bridge(node, msgs)
    threading.Thread(target=serve, args=(bridge, a.bind, a.port), daemon=True).start()
    node.get_logger().info(f'l1w_arc_bridge ({a.mode} mode) on udp {a.bind}:{a.port}')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        # rmw_zenoh keeps non-daemon threads alive after shutdown; without this the
        # process outlives SIGTERM and keeps the UDP port bound.
        os._exit(0)


if __name__ == '__main__':
    main()
