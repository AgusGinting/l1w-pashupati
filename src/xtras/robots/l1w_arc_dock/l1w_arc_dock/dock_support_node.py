#!/usr/bin/env python3
"""dock_support_node: what dharma docking_node needs on the L1W in SDK mode.

dharma docking_node drives the robot (SDK control, through the mux) as on other robots.
This node supplies the two L1W-specific pieces, through arc_bridge (UDP JSON on localhost,
because the vendor stack lives on another RMW and domain):

  tag TF   front_camera_optical_frame -> arc_dockbase -> charging_dock, from the vendor's
           calibrated AprilTag pose (perception is switched on only while docking, recording
           the tag or localizing from it needs it)
  hooks    /l1w/dock_power/on|off (std_srvs/Trigger) -> arc_platform powers the dock
  tags     /l1w/record_tags, /l1w/localize: localization's services with perception on meanwhile

It never commands motion or control right, and sends ARC nothing but perception and power.
"""
import collections
from functools import partial
import json
import math
import socket
import threading
import time
import traceback

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import (ExternalShutdownException, MultiThreadedExecutor,
                             SingleThreadedExecutor)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster
from dharma_interfaces.msg import (DockingStatus, LocalizationStatus, NavigationStatus,
                                   SiteStatus, Waypoint)
from dharma_interfaces.srv import GoTo, SetPath

from l1w_arc_dock import dock_geometry as g
from l1w_arc_dock.seat_pose import dock_tag, seated_pose

S = DockingStatus
# l1w_driver control_mode names (/l1w/diagnostics): crawl (sit_down) -> stand keeps the soft stop,
# a stand-up from passive (emergency_stop) loses it (04:40 soft after crawl/stand; 05:23 dropped).
# What a standing dog reports is not certain (stand_up/move/null), so 'not passive' counts as up.
PASSIVE_CM = ('emergency_stop',)
UP_CM = ('move', 'balance_stand')   # stood up and holding (standing reports 'move')
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
TF_QOS = QoSProfile(depth=1000, durability=DurabilityPolicy.VOLATILE,
                    reliability=ReliabilityPolicy.RELIABLE)
TF_STATIC_QOS = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
PERCEPTION_RESEND_S = 2.0  # while on: a restarted bridge picks perception up again
POWER_FAILED = ('error', 'lost')
REASONS = {  # bridge error code -> what the operator reads in the hook result
    'NO_CONTACT': 'kutub dock tidak menyentuh',
    'NO_POWER': 'dock tidak menyala setelah kontak',
    'ARC_STATE_MACHINE_RUNNING': 'arc_state_machine vendor masih jalan (dock_mode.sh sdk)',
    'NOT_READY': 'arc_bridge belum selesai memeriksa publisher /arc/arc_state',
    'BRIDGE_UNREACHABLE': 'arc_bridge tidak terjangkau',
}


def motion_of(twist):
    """Largest body rate of an odom twist: linear x/y (m/s) and angular x/y/z (rad/s)."""
    lin, ang = twist.linear, twist.angular
    return max(abs(lin.x), abs(lin.y), abs(ang.x), abs(ang.y), abs(ang.z))


def charge_state(state, power):
    """/l1w/charge_state (driver contract: idle|docking|charging|undocking|error)."""
    if state == S.FAILED or power in POWER_FAILED:
        return 'error'
    if state == S.UNDOCKING:
        return 'undocking'
    if power == 'on':
        return 'charging'
    if state == S.IDLE:
        return 'idle'
    return 'docking'


def reason_text(rep):
    """Short operator text for a failed bridge reply."""
    code = (rep.get('error') or rep.get('reason') or 'unknown').strip()
    head = code.split()[0] if code else 'unknown'
    return f'{code}: {REASONS[head]}' if head in REASONS else code


def side_node(context, name):
    """A node outside the MultiThreadedExecutor (no remaps, parameters or rosout of its own).

    Waking that executor per message was most of this node's CPU. Odom (dock_sit only) and TF
    (go home only) wait in DDS on side nodes until taken, the status inputs get a cheap executor
    of their own. Subscriptions stay permanent: destroying one an executor waits on crashed the
    node (InvalidHandle, 05:50:41)."""
    return rclpy.create_node(name, context=context, use_global_arguments=False,
                             start_parameter_services=False, enable_rosout=False)


def take_all(sub, raw=False):
    """Yield the queued messages of a subscription on an unspun side node, oldest first."""
    while True:
        with sub.handle:
            taken = sub.handle.take_message(sub.msg_type, raw)
        if taken is None:
            return
        yield taken[0]


class Bridge:
    """UDP JSON client for arc_bridge; one socket per call keeps threads apart."""

    def __init__(self, host, port):
        self.addr = (host, port)
        self.seq = 0
        self.lock = threading.Lock()

    def call(self, cmd, timeout, **fields):
        with self.lock:
            self.seq += 1
            seq = self.seq
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(timeout)
        try:
            s.sendto(json.dumps(dict(fields, cmd=cmd, seq=seq)).encode(), self.addr)
            while True:
                rep = json.loads(s.recvfrom(65535)[0])
                if rep.get('seq') == seq:
                    return rep
        except (OSError, ValueError) as e:
            return {'ok': False, 'error': f'BRIDGE_UNREACHABLE {e}', 'online': False}
        finally:
            s.close()


class DockSupportNode(Node):
    def __init__(self):
        super().__init__('dock_support_node')
        p = self.declare_parameter
        self.bridge = Bridge(p('bridge_host', '127.0.0.1').value, p('bridge_port', 47220).value)
        self.camera_frame = p('camera_frame', 'front_camera_optical_frame').value
        self.dockbase_frame = p('dockbase_frame', 'arc_dockbase').value
        self.tag_frame = p('tag_frame', 'charging_dock').value
        self.T_vbase_cam = g.from_rows(p('T_vbase_cam', g.T_VBASE_CAM).value)
        T_tag_dockbase = g.from_rows(p('T_tag_dockbase', g.T_TAG_DOCKBASE).value)
        rate = float(p('poll_rate', 20.0).value)
        self.perception_states = set(p('perception_states', [1, 2, 3, 4, 5, 6, 9]).value)
        self.power_timeout = float(p('power_timeout', 25.0).value)
        robot_ns = '/' + p('robot_ns', 'l1w').value.strip('/')
        # dock_sit: motor stop (CMD_EMERGENCY_STOP) lowers the body softly (ctrl_mode 0x33, ~2 s)
        # only after the dog entered SDK mode from REMOTE while standing; once stood up from
        # passive with CMD_STAND_UP (e.g. undock) it drops limp (0x12 -> 0x0). Tested 05:23/05:28:
        # stand_up -> e-stop dropped; stand_up -> remote -> sdk -> e-stop was soft. So dock_sit
        # flips REMOTE -> SDK first, then waits for stillness. A 1 s gap was too short for the flip
        # back (sdk ignored, dog stayed REMOTE, SDK e-stop ignored there!), hence the verify loop.
        self.still_threshold = float(p('still_threshold', 0.012).value)
        self.still_hold = float(p('still_hold', 1.5).value)
        self.still_timeout = float(p('still_timeout', 12.0).value)
        self.flip_gap = float(p('mode_flip_gap', 2.0).value)
        self.sit_deadline = float(p('sit_deadline', 25.0).value)   # < docking hooks timeout 30
        self.odom_topic = f'{robot_ns}/odom'
        self.recent = collections.deque()
        self.last_motion_t = time.monotonic()
        self.odom_seen = False
        self.function_mode, self.function_mode_t = None, 0.0
        self.control_mode, self.control_mode_t = None, 0.0
        self.stand_after = float(p('stand_after_stop', 10.5).value)  # dog refuses stand before
        self.stop_t = -1e9            # last motor stop sent by dock_sit (monotonic)
        self.soft_armed = False       # unknown at start: flip before the first sit
        self.preflip = None
        self.flipping = False

        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.dock_state = S.IDLE
        self.power = 'off'
        self.want_perception = False
        self.tag_needed = False       # record_tags / localize running
        self.tag_wait = float(p('tag_wait', 6.0).value)  # s until the first pose of the dock tag
        self.sent_perception, self.sent_at = None, 0.0
        self.last_charge = None
        self.last_stamp_ns = None
        self.last_pose = None

        self.tf = TransformBroadcaster(self)
        static = StaticTransformBroadcaster(self)
        static.sendTransform(self.transform(
            self.dockbase_frame, self.tag_frame, g.dockbase_to_tag(T_tag_dockbase),
            self.get_clock().now().to_msg()))
        self.charge_pub = self.create_publisher(String, f'{robot_ns}/charge_state', LATCHED)
        # status inputs (docking and navigation status at 20 Hz): spin_inputs, from the end of
        # __init__ (the callbacks need every attribute)
        self.inputs = side_node(self.context, 'dock_support_inputs')
        self.inputs_exec = SingleThreadedExecutor(context=self.context)
        self.inputs_exec.add_node(self.inputs)
        listen = self.inputs.create_subscription
        listen(DockingStatus, p('docking_status_topic', '/docking/status').value,
               self.on_docking, LATCHED)
        self.create_service(Trigger, f'{robot_ns}/dock_power/on', self.srv_power_on,
                            callback_group=cb)
        self.create_service(Trigger, f'{robot_ns}/dock_power/off', self.srv_power_off,
                            callback_group=cb)
        self.cb = cb
        # odom: on a side node spun only by dock_sit (one at a time: odom_lock); on_odom returns
        # at once unless sitting
        self.sitting = False
        self.odom_node = side_node(self.context, 'dock_support_odom')
        self.odom_sub = self.odom_node.create_subscription(Odometry, self.odom_topic,
                                                           self.on_odom, 10)
        self.odom_exec = SingleThreadedExecutor(context=self.context)
        self.odom_exec.add_node(self.odom_node)
        self.odom_lock = threading.Lock()
        listen(DiagnosticArray, f'{robot_ns}/diagnostics', self.on_diag, 10)
        self.stop_cli = self.create_client(
            Trigger, p('sit_service', f'{robot_ns}/emergency_stop').value, callback_group=cb)
        self.remote_cli = self.create_client(Trigger, f'{robot_ns}/remote_control_right',
                                             callback_group=cb)
        self.sdk_cli = self.create_client(Trigger, f'{robot_ns}/control_right', callback_group=cb)
        self.create_service(Trigger, f'{robot_ns}/dock_sit', self.srv_sit, callback_group=cb)
        self.stand_cli = self.create_client(Trigger, f'{robot_ns}/stand_up', callback_group=cb)
        self.create_service(Trigger, f'{robot_ns}/dock_stand', self.srv_stand, callback_group=cb)
        # go home: planner go_to (or a straight path when the site has no map) to the pre-dock
        # pose in front of the tag, then docking (which turns to find the tag if needed)
        self.predock = [float(v) for v in p('predock', [-0.55, 0.0, 0.0]).value]  # map x y yaw
        # the site's dock tag, once recorded, says where that is: not every map starts seated
        self.predock_default = self.predock
        self.predock_distance = float(p('predock_distance', 1.275).value)
        self.home_nav_timeout = float(p('home_nav_timeout', 180.0).value)
        self.home_dock_timeout = float(p('home_dock_timeout', 240.0).value)
        self.home_thread, self.home_cancel = None, threading.Event()
        self.nav_state, self.nav_msg, self.nav_t, self.nav_left = 0, '', 0.0, float('inf')
        # dock in reach: start docking without waiting for GOAL_REACHED (08:38/08:49 the follower
        # crept within 5 cm but kept replanning, protective field stop on the dock, until timeout)
        self.home_handoff = float(p('home_handoff', 0.4).value)
        self.home_perception_range = float(p('home_perception_range', 3.0).value)
        # 09:48:19 planner 'ARRIVED', follower INACTIVE (no GOAL_REACHED seen): arrived if close
        self.home_arrive = float(p('home_arrive_radius', 0.6).value)
        # /tf read only by map_pose (go home); 1000 deep (tf2_ros: 100) keeps the seconds
        # since the last read at ~200 Hz, the map->odom samples (20 Hz) among them
        self.tf_buffer, self.tf_lock = Buffer(), threading.Lock()
        self.tf_node = side_node(self.context, 'dock_support_tf')
        self.tf_subs = (
            self.tf_node.create_subscription(TFMessage, '/tf', lambda _: None, TF_QOS),
            self.tf_node.create_subscription(TFMessage, '/tf_static', lambda _: None,
                                             TF_STATIC_QOS))
        self.home_pub = self.create_publisher(String, f'{robot_ns}/home_state', LATCHED)
        self.goto_cli = self.create_client(GoTo, '/planner/go_to', callback_group=cb)
        self.path_cli = self.create_client(SetPath, '/navigation/set_path', callback_group=cb)
        self.nav_start_cli = self.create_client(Trigger, '/navigation/start', callback_group=cb)
        self.nav_stop_cli = self.create_client(Trigger, '/navigation/stop', callback_group=cb)
        self.plan_cancel_cli = self.create_client(Trigger, '/planner/cancel', callback_group=cb)
        self.dock_cli = self.create_client(Trigger, '/docking/dock', callback_group=cb)
        self.dock_cancel_cli = self.create_client(Trigger, '/docking/cancel', callback_group=cb)
        listen(NavigationStatus, '/navigation/status', self.on_nav, 10)
        self.create_service(Trigger, f'{robot_ns}/go_home', self.srv_go_home, callback_group=cb)
        self.create_service(Trigger, f'{robot_ns}/go_home_cancel', self.srv_go_home_cancel,
                            callback_group=cb)
        self.home_phase('idle', '')
        # localize on the dock: seated (docked or dock powered), base_link stands seat_distance in
        # front of the site's dock tag; no camera needed (11:10 the front camera starved: no tag)
        self.seat_distance = float(p('seat_distance', 0.725).value)
        self.seat_auto = bool(p('seat_localize', True).value)  # when NONE, while seated
        self.sites_dir = p('sites_dir', '~/.pashupati/sites').value
        self.site, self.seat_sent = '', -1e9
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        listen(SiteStatus, '/site/status', self.on_site, LATCHED)
        listen(LocalizationStatus, '/localization/status', self.on_localization, LATCHED)
        self.create_service(Trigger, f'{robot_ns}/localize_dock', self.srv_localize_dock,
                            callback_group=cb)
        for name, service in (('record_tags', '/localization/record_tags'),
                              ('localize', '/localization/start')):
            cli = self.create_client(Trigger, service, callback_group=cb)
            self.create_service(Trigger, f'{robot_ns}/{name}',
                                partial(self.srv_with_tag, name, cli), callback_group=cb)
        self.tick_period, self.stopping = 1.0 / rate, threading.Event()
        self.inputs_thread = threading.Thread(target=self.spin_inputs, daemon=True)
        self.tick_thread = threading.Thread(target=self.tick_loop, daemon=True)
        self.inputs_thread.start()
        self.tick_thread.start()
        self.get_logger().info(
            f'dock support: TF {self.camera_frame} -> {self.dockbase_frame} -> {self.tag_frame}, '
            f'hooks {robot_ns}/dock_power/on|off, bridge {self.bridge.addr}')

    # ---------------------------------------------------------------- helpers
    def transform(self, parent, child, m, stamp):
        x, y, z, qx, qy, qz, qw = g.to_xyz_quat(m)
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        t.transform.translation.x, t.transform.translation.y = float(x), float(y)
        t.transform.translation.z = float(z)
        t.transform.rotation.x, t.transform.rotation.y = float(qx), float(qy)
        t.transform.rotation.z, t.transform.rotation.w = float(qz), float(qw)
        return t

    def stamp_of(self, stamp_ns):
        """The detection time (same machine clock as the vendor node); now if missing/odd."""
        now = self.get_clock().now()
        if not stamp_ns:
            return now.to_msg()
        age = (now.nanoseconds - int(stamp_ns)) * 1e-9
        return Time(nanoseconds=int(stamp_ns)).to_msg() if -0.5 < age < 2.0 else now.to_msg()

    # ---------------------------------------------------------------- inputs
    def fail(self, what):
        """A callback raised: end the node (respawned), as the executor did."""
        if self.context.ok():
            self.get_logger().error(f'{what} failed:\n{traceback.format_exc()}')
            self.context.try_shutdown()

    def spin_inputs(self):
        """Run the status callbacks."""
        try:
            self.inputs_exec.spin()      # no timeout: spin_once(t) makes a timer per message
        except ExternalShutdownException:
            pass
        except Exception:                                  # noqa: BLE001 (any callback error)
            self.fail('status input')

    def tick_loop(self):
        """tick() at poll_rate on a thread of its own (a timer woke the MultiThreadedExecutor)."""
        due = time.monotonic()
        while not self.stopping.is_set() and self.context.ok():
            try:
                self.tick()
            except Exception:                              # noqa: BLE001 (as a timer callback)
                return self.fail('tick')
            due = max(due + self.tick_period, time.monotonic())   # late: skip, as rcl timers
            self.stopping.wait(due - time.monotonic())

    def on_docking(self, msg):
        with self.lock:
            prev, self.dock_state = self.dock_state, int(msg.state)
            self.update_perception()
        # Flip REMOTE -> SDK once early in the approach, so the sit at the dock is immediate
        # (standing 13-15 s at the dock for the flip + stillness let the robot creep ~5 cm).
        if (self.dock_state in (S.SEARCHING, S.CENTERING) and prev != self.dock_state
                and not self.soft_armed and self.control_mode is not None
                and self.control_mode not in PASSIVE_CM):
            self.start_preflip()

    def start_preflip(self):
        with self.lock:
            if self.preflip is not None and self.preflip.is_alive():
                return
            self.preflip = threading.Thread(target=self.preflip_run, daemon=True)
            self.preflip.start()

    def preflip_run(self):
        ok, why = self.flip_to_sdk(time.monotonic() + 12.0)
        if not ok and self.function_mode != 'sdk':
            self.ask_sdk(time.monotonic() + 3.0)          # never leave the dog in REMOTE
        self.get_logger().info(f'dock pre-flip REMOTE->SDK: {"ok" if ok else why}')

    # ---------------------------------------------------------------- loop
    def tick(self):
        now = time.monotonic()
        with self.lock:
            want = self.want_perception
        if want != self.sent_perception or (want and now - self.sent_at > PERCEPTION_RESEND_S):
            rep = self.bridge.call('perception', 0.3, on=want)
            if rep.get('ok'):
                if want != self.sent_perception:
                    self.get_logger().info(f'perception {"on" if want else "off"}')
                self.sent_perception, self.sent_at = want, now
        st = self.bridge.call('status', 0.3)
        per = st.get('perception') or {}
        pose = per.get('pose')
        if per.get('fresh') and pose and per.get('stamp_ns') != self.last_stamp_ns:
            self.last_stamp_ns = per.get('stamp_ns')  # one TF per detection, not per poll
            self.last_pose = (pose, time.monotonic())
            try:
                T_vbase_dockbase = g.from_xyz_quat(
                    pose['x'], pose['y'], pose['z'], pose['qx'], pose['qy'], pose['qz'], pose['qw'])
            except (KeyError, TypeError, ValueError) as e:
                self.get_logger().warning(f'bad perception pose from the bridge: {e}',
                                          throttle_duration_sec=5.0)
            else:
                self.tf.sendTransform(self.transform(
                    self.camera_frame, self.dockbase_frame,
                    g.cam_to_dockbase(self.T_vbase_cam, T_vbase_dockbase),
                    self.stamp_of(per.get('stamp_ns'))))
        if st.get('online') is not False and 'power' in st:
            with self.lock:
                self.power = st['power']
        with self.lock:
            value = charge_state(self.dock_state, self.power)
        if value != self.last_charge:
            self.last_charge = value
            self.charge_pub.publish(String(data=value))

    # -------------------------------------------------------------- services
    def run_power(self, cmd, target):
        rep = self.bridge.call(cmd, 2.0)
        if not rep.get('ok'):
            return False, reason_text(rep)
        # 'lost' only fails a power-on; switching off from a lost charge is still a success
        failed = POWER_FAILED if target == 'on' else ('error',)
        end = time.monotonic() + self.power_timeout
        power = None
        while time.monotonic() < end:
            st = self.bridge.call('status', 1.0)
            power = st.get('power')
            if power == target:
                return True, ''
            # Off with no contact or no power: the dock never powered. Failing here kept
            # docking_node 'seated' after a missed sit: undock stopped at stop_charge, dock said
            # undock first (NO_CONTACT 04:13, NO_POWER 05:42).
            if target == 'off' and st.get('error') in ('NO_CONTACT', 'NO_POWER'):
                return True, f"{st.get('error')}: nothing to switch off"
            if power in failed:
                return False, reason_text(st)
            time.sleep(0.2)
        return False, f'timeout {self.power_timeout:.0f} s (power={power})'

    def on_odom(self, msg):
        if not self.sitting:
            return
        self.odom_seen = True
        now, tw = time.monotonic(), msg.twist.twist
        self.recent.append((now, abs(tw.linear.x), abs(tw.linear.y), abs(tw.angular.x),
                            abs(tw.angular.y), abs(tw.angular.z)))
        while self.recent and now - self.recent[0][0] > 2.0:
            self.recent.popleft()
        if motion_of(tw) > self.still_threshold:
            self.last_motion_t = now

    def recent_peaks(self, window):
        """Largest |vx vy wx wy wz| over the last `window` s, for the log (compare with dog_task)."""
        now = time.monotonic()
        rows = [r[1:] for r in list(self.recent) if now - r[0] <= window]
        return ' '.join(f'{max(c):.3f}' for c in zip(*rows)) if rows else 'no odom'

    def on_diag(self, msg):
        for st in msg.status:
            for kv in st.values:
                if kv.key == 'function_mode':
                    self.function_mode, self.function_mode_t = kv.value, time.monotonic()
                    if kv.value != 'sdk' and not self.flipping:
                        self.soft_armed = False   # REMOTE outside our flip: the remote may have
                                                  # laid it down / stood it up unseen
                elif kv.key == 'control_mode':
                    if self.control_mode in PASSIVE_CM and kv.value not in PASSIVE_CM:
                        self.soft_armed = False   # stood up from passive: soft stop lost
                    self.control_mode, self.control_mode_t = kv.value, time.monotonic()

    def trigger(self, cli, timeout=3.0, req=None):
        """Call a client (Trigger unless req) from a callback thread within `timeout` s;
        (ok, message)."""
        t0 = time.monotonic()
        if not cli.wait_for_service(timeout_sec=min(2.0, timeout)):
            return False, f'{cli.srv_name} tidak tersedia'
        fut = cli.call_async(req if req is not None else Trigger.Request())
        done = threading.Event()
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(max(0.5, timeout - (time.monotonic() - t0))) or fut.result() is None:
            return False, f'{cli.srv_name} tidak dijawab'
        return fut.result().success, fut.result().message

    def ask_sdk(self, deadline):
        """Send control_right once and wait (diagnostics are 1 Hz) for function_mode 'sdk'."""
        asked = time.monotonic()
        self.trigger(self.sdk_cli, max(0.5, min(2.0, deadline - asked)))
        while time.monotonic() < min(asked + 2.5, deadline):
            if self.function_mode_t > asked + 0.2 and self.function_mode == 'sdk':
                return True
            time.sleep(0.1)
        return False

    def flip_to_sdk(self, deadline):
        """REMOTE -> SDK so the next motor stop lowers softly; must end in SDK (verified)."""
        self.flipping = True
        try:
            ok, why = self.trigger(self.remote_cli, max(0.5, min(3.0, deadline - time.monotonic())))
            if not ok:
                return False, f'remote: {why}'
            time.sleep(self.flip_gap)
            while time.monotonic() < deadline:
                if self.ask_sdk(deadline):
                    self.soft_armed = True    # holds until the next stand-up from passive
                    return True, ''
            return False, f'tidak kembali ke SDK (function_mode={self.function_mode})'
        finally:
            self.flipping = False

    def srv_sit(self, req, res):
        """Hook 'sit': REMOTE -> SDK, wait until still, then motor stop, so it lowers softly.

        Bounded by sit_deadline (< the docking hooks timeout): nothing is sent after it."""
        start = time.monotonic()
        deadline = start + self.sit_deadline
        stop_room = 3.5                                   # kept for the motor stop call
        if self.preflip is not None:
            self.preflip.join(timeout=max(0.0, deadline - stop_room - time.monotonic() - 2.0))
        if self.soft_armed and self.function_mode == 'sdk':
            flipped, flip_why = True, ''                  # flipped earlier (approach or before)
        else:
            flipped, flip_why = self.flip_to_sdk(deadline - stop_room - self.still_hold - 1.0)
        if not flipped and self.function_mode != 'sdk' and not self.ask_sdk(deadline - stop_room):
            # never e-stop from SDK while the dog is in REMOTE: it would be ignored
            res.success = False
            res.message = (f'dock_sit dibatalkan: {flip_why}; robot masih berdiri di mode REMOTE, '
                           f'Stop motor dari app TIDAK bekerja: pindahkan ke SDK')
            self.get_logger().error(f'dock_sit: {res.message}')
            return res
        self.recent.clear()
        still_start = time.monotonic()
        self.odom_seen, self.last_motion_t = False, still_start
        still_end = min(still_start + self.still_timeout, deadline - stop_room)
        still = False
        spin = self.odom_lock.acquire(blocking=False)    # else another sit feeds on_odom
        try:
            if spin:
                for _ in take_all(self.odom_sub, raw=True):   # queued before this window
                    pass
            self.sitting = True
            while time.monotonic() < still_end:
                if self.odom_seen and time.monotonic() - self.last_motion_t >= self.still_hold:
                    still = True
                    break
                if spin:   # on_odom as odom arrives, at most 0.05 s between checks
                    self.odom_exec.spin_once(timeout_sec=0.05)
                else:
                    time.sleep(0.05)
            peaks = self.recent_peaks(self.still_hold)
        finally:
            self.sitting = False
            if spin:
                self.odom_lock.release()
        ok, why = self.trigger(self.stop_cli, max(0.5, deadline - time.monotonic()))
        if not ok and why.endswith(('tidak tersedia', 'tidak dijawab')):
            res.success, res.message = False, f'motor stop gagal: {why}'
            self.get_logger().error(f'dock_sit: {res.message}')
            return res
        if ok:
            self.stop_t = time.monotonic()
        waited = time.monotonic() - start
        res.success = ok
        res.message = (f'motor stop setelah menunggu {waited:.1f} dtk (diam {self.still_hold:.1f} dtk)'
                       if still else
                       f'motor stop: robot tidak diam dalam {still_end - still_start:.0f} dtk, '
                       f'turun mungkin tidak halus')
        if not flipped:
            res.message += f'; pindah REMOTE->SDK gagal ({flip_why}), turun mungkin tidak halus'
        self.get_logger().info(f'dock_sit: {res.message}; peak vx vy wx wy wz over '
                               f'{self.still_hold:.1f} s: {peaks}')
        return res

    def srv_stand(self, req, res):
        """Hook 'stand' (undock): stand up once the dog accepts it, verified by diagnostics.

        Right after a motor stop the dog refuses stand_up (07:08:42: 0x0 -> 0x1 -> 0x0, undock
        FAILED 'held'); it accepts it once passive ~10 s later. Wait for that, then retry."""
        start = time.monotonic()
        deadline = start + self.sit_deadline
        wait = self.stop_t + self.stand_after - start
        if wait > 0.0:
            self.get_logger().info(f'dock_stand: tunggu {wait:.1f} dtk setelah motor stop')
            time.sleep(min(wait, max(0.0, deadline - 4.0 - start)))
        tries = 0
        while time.monotonic() < deadline - 0.5:
            tries += 1
            asked = time.monotonic()
            ok, why = self.trigger(self.stand_cli, max(0.5, min(3.0, deadline - asked)))
            until = min(asked + 4.0, deadline)
            while ok and time.monotonic() < until:
                if self.control_mode_t > asked + 0.5 and self.control_mode in UP_CM:
                    res.success = True
                    res.message = (f'berdiri ({self.control_mode}) setelah {tries}x stand_up, '
                                   f'{time.monotonic() - start:.1f} dtk')
                    self.get_logger().info(f'dock_stand: {res.message}')
                    return res
                time.sleep(0.1)
            if not ok:
                time.sleep(min(1.0, max(0.0, deadline - time.monotonic())))
        res.success = False
        res.message = (f'robot tidak berdiri setelah {tries}x stand_up '
                       f'(control_mode={self.control_mode})')
        self.get_logger().error(f'dock_stand: {res.message}')
        return res

    # ---------------------------------------------------------------- go home
    def on_nav(self, msg):
        with self.lock:
            self.nav_state, self.nav_msg, self.nav_left = int(msg.state), msg.message, msg.remaining
            self.nav_t = time.monotonic()
            self.update_perception()

    def update_perception(self):
        """Docking states, a tag service, or the last metres home (caller holds self.lock).

        Walking home, the dock tag TF turns the lidar dock mask (and tag localization) on, so the
        dock base does not stop the robot in the protective field (09:15 go_home); only within
        home_perception_range since the vendor apriltag costs 30-67 % of a core."""
        home = (getattr(self, 'home_now', '') == 'navigating'
                and self.nav_left <= self.home_perception_range)
        self.want_perception = (self.dock_state in self.perception_states or home
                                or self.tag_needed)

    def home_phase(self, phase, message):
        with self.lock:
            self.home_now = phase
            self.update_perception()
        self.home_pub.publish(String(data=json.dumps({'phase': phase, 'message': message})))
        text = f'go_home: {phase} {message}'.rstrip()
        if phase == 'failed':          # one call site per severity (rclpy refuses a change)
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)

    def srv_go_home(self, req, res):
        with self.lock:
            if self.home_thread is not None and self.home_thread.is_alive():
                res.success, res.message = False, f'sudah berjalan ({self.home_now})'
                return res
            if self.dock_state == S.DOCKED or self.dock_state not in (S.IDLE, S.FAILED):
                res.success, res.message = False, f'docking sibuk/di dock (state {self.dock_state})'
                return res
            self.home_cancel.clear()
            self.home_thread = threading.Thread(target=self.home_run, daemon=True)
            self.home_thread.start()
        res.success, res.message = True, 'started'
        return res

    def srv_go_home_cancel(self, req, res):
        running = self.home_thread is not None and self.home_thread.is_alive()
        self.home_cancel.set()
        if running and self.home_now == 'docking':
            self.trigger(self.dock_cancel_cli, 3.0)
        elif running:
            self.trigger(self.plan_cancel_cli, 2.0)
            self.trigger(self.nav_stop_cli, 3.0)
        res.success, res.message = True, 'cancelled' if running else 'tidak sedang pulang'
        return res

    def map_pose(self):
        """The robot's (x, y, yaw) in the map, or None."""
        with self.tf_lock:
            dynamic, static = self.tf_subs
            for msg in take_all(static):
                for t in msg.transforms:
                    self.tf_buffer.set_transform_static(t, 'default_authority')
            for msg in take_all(dynamic):
                for t in msg.transforms:
                    self.tf_buffer.set_transform(t, 'default_authority')
            try:
                t = self.tf_buffer.lookup_transform('map', 'base_link', Time()).transform
            except Exception:                              # noqa: BLE001 (tf2 raises several)
                return None
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def near_predock(self):
        """The robot stands within home_arrive_radius of the pre-dock pose (map)."""
        pose = self.map_pose()
        return pose is not None and math.hypot(pose[0] - self.predock[0],
                                               pose[1] - self.predock[1]) <= self.home_arrive

    def home_drive(self):
        """Start navigation to the pre-dock pose: planner first, a straight path without a map."""
        x, y, yaw = self.predock
        ok, why = self.trigger(self.goto_cli, 5.0, GoTo.Request(x=x, y=y, yaw=yaw))
        if ok:
            return True, 'planner'
        pose = self.map_pose()
        if pose is None:
            return False, f'planner: {why}; posisi di peta tidak diketahui (map -> base_link)'
        path = SetPath.Request(waypoints=[Waypoint(x=pose[0], y=pose[1], yaw=pose[2]),
                                          Waypoint(x=x, y=y, yaw=yaw)],
                               process=True, source='go_home')
        ok2, why2 = self.trigger(self.path_cli, 3.0, path)
        if ok2:
            ok2, why2 = self.trigger(self.nav_start_cli, 3.0)
        return ok2, (f'jalur lurus (planner: {why})' if ok2 else f'planner: {why}; jalur: {why2}')

    def home_wait(self, done, failed, timeout, what):
        """Wait until done() / failed() (after a fresh sample) or cancel / timeout; '' when done."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.home_cancel.is_set():
                return 'cancelled'
            if done():
                return ''
            why = failed()
            if why:
                return why
            time.sleep(0.2)
        return f'{what} lebih dari {timeout:.0f} dtk'

    def predock_pose(self):
        """Map (x, y, yaw) in front of the site's dock tag; the configured one without a tag."""
        try:
            return seated_pose(dock_tag(self.sites_dir, self.site, self.tag_frame),
                               self.predock_distance)
        except ValueError as e:
            self.get_logger().warning(f'go_home: titik depan dock dari setelan ({e})')
            return self.predock_default

    def home_run(self):
        self.predock = self.predock_pose()
        with self.lock:
            self.nav_left = float('inf')   # forget the last run's remaining until a fresh status
        self.home_phase('navigating', 'ke depan dock')
        t0, before, seen = time.monotonic(), self.nav_state, [False]
        ok, how = self.home_drive()
        if not ok:
            return self.home_phase('failed', how)
        self.home_phase('navigating', how)
        nav = NavigationStatus

        def nav_now(state):
            # a state left from an earlier run counts only once this run was seen moving
            fresh = self.nav_t > t0
            if fresh and self.nav_state in (nav.JOINING, nav.FOLLOWING, nav.APPROACHING):
                seen[0] = True
            return fresh and self.nav_state == state and (seen[0] or state != before)

        def nav_failed():
            if nav_now(nav.FAILED):
                return f'navigasi gagal: {self.nav_msg}'
            if seen[0] and nav_now(nav.INACTIVE):
                return 'navigasi berhenti (stop dari luar?)'
            return ''

        def nav_done():
            if nav_now(nav.GOAL_REACHED):
                return True
            if seen[0] and nav_now(nav.INACTIVE) and self.near_predock():
                return True   # the planner ends its goal (ARRIVED) and the follower goes INACTIVE
            moving = (nav.JOINING, nav.FOLLOWING, nav.APPROACHING, nav.PAUSED, nav.BLOCKED)
            return (seen[0] and self.nav_t > t0 and self.nav_state in moving
                    and self.nav_left <= self.home_handoff)

        why = self.home_wait(nav_done, nav_failed, self.home_nav_timeout, 'navigasi')
        if why:
            if why != 'cancelled':
                self.trigger(self.plan_cancel_cli, 2.0)
                self.trigger(self.nav_stop_cli, 3.0)
            return self.home_phase('cancelled' if why == 'cancelled' else 'failed', why)
        self.trigger(self.plan_cancel_cli, 2.0)                # docking drives from here on
        self.trigger(self.nav_stop_cli, 3.0)
        self.home_phase('docking', 'mencari tag dan docking')
        ok, why = self.trigger(self.dock_cli, 5.0)
        if not ok:
            return self.home_phase('failed', f'docking: {why}')
        t1, busy = time.monotonic(), [False]

        def docked():
            if self.dock_state not in (S.IDLE, S.FAILED, S.DOCKED):
                busy[0] = True
            return self.dock_state == S.DOCKED

        def dock_failed():
            if busy[0] and self.dock_state == S.FAILED:
                return 'docking gagal (lihat status docking)'
            if busy[0] and self.dock_state == S.IDLE:
                return 'docking dibatalkan'
            return ''

        why = self.home_wait(docked, dock_failed, self.home_dock_timeout, 'docking')
        if why == 'cancelled':
            return self.home_phase('cancelled', why)
        if why:
            return self.home_phase('failed', why)
        self.home_phase('docked', f'di dock setelah {time.monotonic() - t1:.0f} dtk docking')

    def seated_pose_text(self):
        """The robot sits now: last dockbase pose in vendor baselink, as a seated tag distance.

        Calibrated on two seats: vendor x -0.0068 = 0.7148 m (charges), -0.0468 = 0.6741 (no contact)."""
        if self.last_pose is None:
            return 'pose duduk: tidak ada data perception'
        pose, t = self.last_pose
        yaw = math.degrees(2 * math.atan2(pose.get('qz', 0.0), pose.get('qw', 1.0)))
        return (f'pose duduk: jarak ~{0.7148 + pose["x"] + 0.0068:.3f} m (target 0.715), '
                f'vendor x {pose["x"]:+.4f} y {pose["y"]:+.4f} yaw {yaw:+.2f} deg, '
                f'umur {time.monotonic() - t:.1f} s')

    def srv_power_on(self, req, res):
        self.get_logger().info(f'dock_power/on: {self.seated_pose_text()}')
        ok, why = self.run_power('power_on', 'on')
        res.success, res.message = ok, 'dock ON, mengisi' if ok else f'dock gagal ON: {why}'
        self.get_logger().info(f'dock_power/on: {res.message}')
        return res

    def on_site(self, msg):
        self.site = msg.site

    def on_localization(self, msg):
        """Lost while seated (reboot, site switch): localize from the dock, every 10 s at most."""
        if msg.state == LocalizationStatus.NONE and self.seat_auto and self.seated() \
                and time.monotonic() - self.seat_sent > 10.0:
            self.get_logger().info(f'localize_dock (otomatis): {self.localize_seated()[1]}')

    def seated(self):
        with self.lock:
            return self.dock_state == S.DOCKED or self.power == 'on'

    def localize_seated(self):
        """Publish the seated map pose as a pose estimate; (ok, message for the operator)."""
        self.seat_sent = time.monotonic()
        try:
            tag = dock_tag(self.sites_dir, self.site, self.tag_frame)
            x, y, yaw = seated_pose(tag, self.seat_distance)
        except ValueError as e:
            return False, str(e)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = 'map', self.get_clock().now().to_msg()
        pose = msg.pose.pose
        pose.position.x, pose.position.y = x, y
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        # shortcut: the seat is taken as straight in front of the tag (seats measured within
        # 2.5 cm sideways, 0.715-0.739 m deep); use the vendor seat pose if that is not enough
        cov[0] = cov[7] = 0.03 ** 2
        cov[35] = math.radians(2.0) ** 2
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)
        return True, (f'terlokalisasi di dock {self.site}: x {x:+.2f} y {y:+.2f} '
                      f'yaw {math.degrees(yaw):+.0f} deg')

    def srv_localize_dock(self, req, res):
        if self.seated():
            res.success, res.message = self.localize_seated()
        else:
            res.success, res.message = False, 'robot tidak duduk di dock (dock belum menyala)'
        self.get_logger().info(f'localize_dock: {res.message}')
        return res

    def srv_with_tag(self, name, cli, _req, res):
        """Localization's service while the vendor tag reader runs (off otherwise: CPU)."""
        with self.lock:
            if self.tag_needed:
                res.success, res.message = False, 'masih membaca tag, tunggu sebentar'
                return res
            self.tag_needed, start = True, time.monotonic()
            self.update_perception()
        try:
            seen = False
            while not seen and time.monotonic() < start + self.tag_wait:
                time.sleep(0.1)
                seen = self.last_pose is not None and self.last_pose[1] > start
            time.sleep(0.5 if seen else 0.0)              # its TF reaches localization
            res.success, res.message = self.trigger(cli, 8.0)  # record_tags takes 2 s
        finally:
            with self.lock:
                self.tag_needed = False
                self.update_perception()
        if not res.success and not seen:
            res.message = ('tag dock tidak terlihat: hadapkan robot ke tag, jarak sekitar 1 m '
                           f'({res.message})')
        elif not res.success and name == 'record_tags' and self.tag_saved():
            res.message = (f'tag dock sudah tersimpan di situs {self.site}, tidak perlu direkam '
                           f'ulang ({res.message})')
        self.get_logger().info(f'{name}: {res.message}')
        return res

    def tag_saved(self):
        """Whether the active site already has its dock tag."""
        try:
            return bool(dock_tag(self.sites_dir, self.site, self.tag_frame))
        except ValueError:
            return False

    def srv_power_off(self, req, res):
        ok, why = self.run_power('power_off', 'off')
        res.success, res.message = ok, 'dock OFF' if ok else f'dock gagal OFF: {why}'
        self.get_logger().info(f'dock_power/off: {res.message}')
        return res

    def destroy_node(self):
        self.stopping.set()
        self.inputs_exec.shutdown(timeout_sec=1.0)         # ends spin_inputs
        for thread in (self.inputs_thread, self.tick_thread):
            thread.join(timeout=2.0)
        self.odom_exec.shutdown(timeout_sec=0.0)
        for side in (self.inputs, self.odom_node, self.tf_node):
            side.destroy_node()
        return super().destroy_node()


def main():
    rclpy.init()
    node = DockSupportNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
