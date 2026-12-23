"""Inputs off the MultiThreadedExecutor: status on an executor of its own, the bridge poll on a
thread, odom (dock_sit) and TF (go home) taken only when needed (ROS)."""
import json
import socket
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from l1w_arc_dock.dock_support_node import LATCHED, DockSupportNode  # noqa: E402

STOP, THREADS, BRIDGE = threading.Event(), [], {}


class FakeBridge:
    """arc_bridge's UDP status: power as set, perception requests recorded."""

    def __init__(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(0.2)
        self.port, self.power, self.perception = self.sock.getsockname()[1], 'off', []
        self.tag = False                                  # the dock tag is in view
        threading.Thread(target=self.serve, daemon=True).start()

    def serve(self):
        while not STOP.is_set():
            try:
                data, addr = self.sock.recvfrom(65535)
            except OSError:
                continue
            req = json.loads(data)
            if req['cmd'] == 'perception':
                self.perception.append(req['on'])
            on = bool(self.perception) and self.perception[-1]
            per = {'on': on, 'fresh': True, 'stamp_ns': time.time_ns(), 'pose': {
                'x': 0.78, 'y': 0.0, 'z': -0.14, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}}
            self.sock.sendto(json.dumps({
                'ok': True, 'seq': req['seq'], 'online': True, 'power': self.power,
                'perception': per if on and self.tag else None}).encode(), addr)


@pytest.fixture
def rig():
    STOP.clear()
    BRIDGE['now'] = bridge = FakeBridge()
    rclpy.init(args=['--ros-args', '-p', 'still_hold:=0.4', '-p', 'still_timeout:=4.0',
                     '-p', 'sit_deadline:=10.0', '-p', f'bridge_port:={bridge.port}'])
    node = DockSupportNode()
    helper = rclpy.create_node('reader_test_helper')
    yield node, helper
    STOP.set()                                            # the odom publishers, the bridge
    for thread in THREADS:
        thread.join()
    THREADS.clear()
    node.destroy_node()
    helper.destroy_node()
    rclpy.try_shutdown()


def matched(pub, timeout=5.0):
    end = time.monotonic() + timeout
    while pub.get_subscription_count() < 1 and time.monotonic() < end:
        time.sleep(0.05)
    return pub.get_subscription_count() >= 1


def tf(helper, parent, child, x):
    t = TransformStamped()
    t.header.stamp = helper.get_clock().now().to_msg()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.rotation.w = x, 1.0
    return t


def topics(node):
    return {s.topic_name for s in node.subscriptions}


def test_no_subscription_wakes_the_multithreaded_executor(rig):
    node, _ = rig
    assert not topics(node) and not list(node.timers)
    assert topics(node.inputs) == {'/docking/status', '/l1w/diagnostics', '/navigation/status',
                                   '/site/status', '/localization/status'}
    assert topics(node.odom_node) == {'/l1w/odom'}
    assert topics(node.tf_node) == {'/tf', '/tf_static'}


def test_status_inputs_reach_the_callbacks(rig):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from dharma_interfaces.msg import DockingStatus
    node, helper = rig
    diag = helper.create_publisher(DiagnosticArray, '/l1w/diagnostics', 10)
    assert matched(diag)
    diag.publish(DiagnosticArray(status=[DiagnosticStatus(values=[
        KeyValue(key='function_mode', value='sdk'), KeyValue(key='control_mode', value='move')])]))
    dock = helper.create_publisher(DockingStatus, '/docking/status', LATCHED)
    dock.publish(DockingStatus(state=DockingStatus.APPROACHING))
    end = time.monotonic() + 3.0
    while time.monotonic() < end and not (node.control_mode == 'move'
                                          and node.dock_state == DockingStatus.APPROACHING):
        time.sleep(0.05)
    assert node.function_mode == 'sdk' and node.control_mode == 'move'
    assert node.dock_state == DockingStatus.APPROACHING and node.want_perception
    end = time.monotonic() + 3.0                          # the tick switches perception on
    while time.monotonic() < end and True not in BRIDGE['now'].perception:
        time.sleep(0.05)
    assert BRIDGE['now'].perception[-1] is True


def test_tick_publishes_the_charge_state(rig):
    node, helper = rig
    seen = []
    helper.create_subscription(String, '/l1w/charge_state', lambda m: seen.append(m.data),
                               LATCHED)
    end = time.monotonic() + 5.0
    while time.monotonic() < end and 'idle' not in seen:
        rclpy.spin_once(helper, timeout_sec=0.1)
    BRIDGE['now'].power = 'on'
    while time.monotonic() < end and 'charging' not in seen:
        rclpy.spin_once(helper, timeout_sec=0.1)
    assert seen[:1] == ['idle'] and seen[-1] == 'charging'


def test_map_pose_takes_the_queued_tf(rig):
    node, helper = rig
    pub = helper.create_publisher(TFMessage, '/tf', 100)
    assert matched(pub)
    assert node.map_pose() is None
    for _ in range(30):                                   # queued while nobody reads them
        pub.publish(TFMessage(transforms=[tf(helper, 'map', 'odom', 1.0)]))
        pub.publish(TFMessage(transforms=[tf(helper, 'odom', 'base_link', 0.5)]))
        time.sleep(0.01)
    end, pose = time.monotonic() + 3.0, None
    while pose is None and time.monotonic() < end:
        pose = node.map_pose()
        time.sleep(0.05)
    assert pose == pytest.approx((1.5, 0.0, 0.0))


def odom(vx):
    msg = Odometry()
    msg.twist.twist.linear.x = vx
    return msg


def sit(node):
    node.soft_armed, node.function_mode = True, 'sdk'    # flipped on the approach
    node.trigger = lambda cli, timeout=3.0, req=None: (True, 'ok')
    t0 = time.monotonic()
    res = node.srv_sit(None, Trigger.Response())
    return res, time.monotonic() - t0


def publish(pub, steps, hz=50.0):
    def run():
        for vx, secs in steps:
            end = time.monotonic() + secs
            while time.monotonic() < end and not STOP.is_set():
                pub.publish(odom(vx))
                time.sleep(1.0 / hz)
    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    THREADS.append(thread)
    return thread


def test_sit_waits_until_odom_is_still(rig):
    node, helper = rig
    pub = helper.create_publisher(Odometry, '/l1w/odom', 10)
    assert matched(pub)
    publish(pub, [(0.2, 1.0), (0.0, 5.0)])                # walking 1 s, then still
    res, waited = sit(node)
    assert res.success and 'setelah menunggu' in res.message, res.message
    assert 1.3 <= waited < 3.0                            # 1 s moving + still_hold 0.4


def test_sit_ignores_odom_queued_before_it(rig):
    node, helper = rig
    pub = helper.create_publisher(Odometry, '/l1w/odom', 10)
    assert matched(pub)
    publish(pub, [(0.5, 0.3)]).join()                     # moving, before the sit
    publish(pub, [(0.0, 5.0)])
    res, waited = sit(node)
    assert res.success and 'setelah menunggu' in res.message, res.message
    assert waited < 1.0                                   # still_hold 0.4, not reset by old odom


def test_sit_without_odom_times_out_and_stops(rig):
    node, _ = rig
    res, waited = sit(node)
    assert res.success and 'tidak diam' in res.message
    assert 3.9 <= waited < 6.0                            # still_timeout 4 s (WSL under load)


def call(node, helper, service):
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(helper)
    client = helper.create_client(Trigger, service)
    try:
        end = time.monotonic() + 5.0
        while not client.service_is_ready() and time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)
        future = client.call_async(Trigger.Request())
        executor.spin_until_future_complete(future, timeout_sec=15.0)
        return future.result()
    finally:
        executor.shutdown()


@pytest.mark.parametrize('name, service', [('record_tags', '/localization/record_tags'),
                                           ('localize', '/localization/start')])
def test_a_tag_service_runs_with_perception_on_then_off(rig, name, service):
    node, helper = rig
    bridge, during = BRIDGE['now'], []
    bridge.tag = True

    def serve(_req, res):
        during.append((bridge.perception[-1], node.last_pose is not None))
        res.success, res.message = True, 'saved'
        return res

    helper.create_service(Trigger, service, serve)
    res = call(node, helper, f'/l1w/{name}')
    assert res.success and res.message == 'saved'
    assert during == [(True, True)]
    end = time.monotonic() + 3.0
    while time.monotonic() < end and bridge.perception[-1]:
        time.sleep(0.05)
    assert bridge.perception[-1] is False


def test_record_tags_says_when_the_dock_tag_is_not_in_view(rig):
    node, helper = rig
    node.tag_wait = 1.0

    def serve(_req, res):
        res.success, res.message = False, 'no tag recorded'
        return res

    helper.create_service(Trigger, '/localization/record_tags', serve)
    res = call(node, helper, '/l1w/record_tags')
    assert not res.success and 'tidak terlihat' in res.message and 'no tag recorded' in res.message
    assert not node.tag_needed


def test_record_tags_says_when_the_dock_tag_is_already_saved(rig, tmp_path):
    node, helper = rig
    BRIDGE['now'].tag = True
    node.sites_dir, node.site = str(tmp_path), 'luar_1'
    (tmp_path / 'luar_1').mkdir()
    (tmp_path / 'luar_1' / 'tags.json').write_text(json.dumps({'charging_dock': {'x': 1.3}}))

    def serve(_req, res):
        res.success, res.message = False, 'no tag recorded'
        return res

    helper.create_service(Trigger, '/localization/record_tags', serve)
    res = call(node, helper, '/l1w/record_tags')
    assert not res.success and 'sudah tersimpan di situs luar_1' in res.message


def test_the_way_home_ends_in_front_of_the_recorded_tag(rig, tmp_path):
    node, _ = rig
    node.sites_dir, node.site = str(tmp_path), 'luar_1'
    assert node.predock_pose() == [-0.55, 0.0, 0.0]       # no tag yet: as configured
    (tmp_path / 'luar_1').mkdir()
    (tmp_path / 'luar_1' / 'tags.json').write_text(json.dumps({'charging_dock': {
        'x': 1.346, 'y': -0.089, 'z': 0.105, 'qx': 0.5, 'qy': -0.5, 'qz': -0.5, 'qw': 0.5}}))
    assert node.predock_pose() == pytest.approx((0.071, -0.089, 0.0), abs=1e-6)
