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
    bridge = Bridge(node, msgs)
    threading.Thread(target=serve, args=(bridge, a.bind, a.port), daemon=True).start()
    node.get_logger().info(f'l1w_arc_bridge on udp {a.bind}:{a.port}')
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
