"""State, pose, camera and cloud the handheld gets: the same however the topics are read."""

from __future__ import annotations

import time

from builtin_interfaces.msg import Time
import cv2
from geometry_msgs.msg import TransformStamped, Twist
import numpy as np
from pashupati_bridge.core import protocol
import pytest
from sensor_msgs.msg import CompressedImage, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from teleop_rig import wait_until
from tf2_msgs.msg import TFMessage

from dharma_interfaces.msg import DockingStatus, NavigationStatus
from dharma_utils.math import default_rng
from dharma_utils.ros import COMMAND, LATCHED, SENSOR
from dharma_utils.ros.pointcloud import read_xyz

CAMERA = '/camera/camera/color/image_raw/compressed'
CLOUD = '/cloud_registered_body'


def transform(parent: str, child: str, x: float, y: float, yaw: float) -> TransformStamped:
    """Return a planar transform stamped now."""
    t = TransformStamped()
    ns = time.time_ns()
    t.header.stamp = Time(sec=ns // 10**9, nanosec=ns % 10**9)
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = np.sin(yaw / 2), np.cos(yaw / 2)
    return t


def streams_of(rig, sock, frames: dict, reassembler) -> dict:
    """Collect the complete chunked payloads waiting on sock into frames (stream -> list)."""
    while True:
        try:
            data, _ = sock.recvfrom(65535)
        except (TimeoutError, BlockingIOError, OSError):
            return frames
        done = reassembler.push(data)
        if done is not None:
            frames.setdefault(done[0], []).append(done[2])


@pytest.fixture
def pub(rig):
    """Provide create_publisher of a node spun by the rig."""
    return rig.listener.create_publisher


def hello(rig, streams: dict):
    """Connect a client with the given streams choice."""
    sock = rig.client()
    rig.send(sock, {'t': 'hello', 'streams': streams})
    return sock


def test_navigation_docking_and_cmd_vel_reach_the_state(rig, pub):
    """The last navigation status, docking status and cmd_vel are in the state message."""
    nav = pub(NavigationStatus, 'navigation/status', 10)
    dock = pub(DockingStatus, 'docking/status', LATCHED)
    cmd = pub(Twist, 'cmd_vel', COMMAND)
    sock = hello(rig, {})
    states: list = []

    def arrived():
        following = NavigationStatus.FOLLOWING
        nav.publish(NavigationStatus(state=following, index=4, count=10, message='ok'))
        dock.publish(DockingStatus(state=DockingStatus.UNDOCKING, message='m', charging=False))
        twist = Twist()
        twist.linear.x, twist.linear.y, twist.angular.z = 0.304, -0.1, 0.25
        cmd.publish(twist)
        rig.spin(0.15)
        states.extend(m for m in rig.received(sock) if m['t'] == 'state')
        return bool(states) and states[-1]['cmd'] == [0.3, -0.1, 0.25] and states[-1]['docking']

    assert wait_until(rig, arrived)
    state = states[-1]
    assert state['nav'] == 'FOLLOWING'
    assert (state['nav_msg'], state['mission']) == ('ok', 'waypoint 5/10')
    assert state['docking'] == {'state': 'undocking', 'message': 'm', 'charging': False}


def test_pose_comes_from_tf(rig, pub):
    """state.pose is map <- base from /tf."""
    frames = rig.node.robot.frames
    tf = pub(TFMessage, '/tf', 100)
    sock = hello(rig, {})
    states: list = []

    def posed():
        tf.publish(TFMessage(transforms=[transform(frames.map, frames.base, 1.5, -2.25, 0.5)]))
        rig.spin(0.15)
        states.extend(m for m in rig.received(sock) if m['t'] == 'state')
        return bool(states) and states[-1]['pose'] is not None

    assert wait_until(rig, posed)
    assert states[-1]['pose'] == [1.5, -2.25, 0.5]
    polled = [*rig.node.streams.tf_subs, *rig.node.telemetry.polled]
    assert len(polled) == 5
    for sub in polled:  # with their event handlers: no wake-up per message, no busy loop
        assert not any(rig.executor.can_execute(e) for e in (sub, *sub.event_handlers))


def test_service_clients_are_waited_on_only_while_a_request_is_pending(rig):
    """An idle client stays out of the wait set; one with a request in flight is in it."""
    client = rig.node.calls.table['nav_start'][0]
    assert len(list(rig.node.clients)) > 20
    assert not any(rig.executor.can_execute(c) for c in rig.node.clients)
    future = client.call_async(client.srv_type.Request())  # no server: stays pending
    assert rig.executor.can_execute(client)
    client.remove_pending_request(future)
    assert not rig.executor.can_execute(client)


def test_cloud_is_the_downsampled_cloud_in_the_robot_frame(rig, pub):
    """The lidar stream is pack_points(voxel_downsample(cloud in base)) of the message sent."""
    base = rig.node.robot.frames.base
    static = pub(TFMessage, '/tf_static', LATCHED)
    static.publish(TFMessage(transforms=[transform(base, 'lidar_test', 0.2, 0.1, np.pi / 2)]))
    cloud_pub = pub(PointCloud2, CLOUD, SENSOR)
    rng = default_rng(3)
    xyz = rng.uniform(-5.0, 5.0, (5000, 3)).astype(np.float32)
    cloud = create_cloud_xyz32(Header(frame_id='lidar_test'), xyz.tolist())
    sock = hello(rig, {'lidar': True})
    got: dict = {}
    reassembler = protocol.Reassembler()

    def sent():
        cloud_pub.publish(cloud)
        rig.send(sock, {'t': 'ping', 'ts': 0})  # the session stays alive however slow
        rig.spin(0.4)  # lidar_hz 2
        return protocol.STREAM_LIDAR in streams_of(rig, sock, got, reassembler)

    assert wait_until(rig, sent, timeout=8.0)
    extrinsic = rig.node.streams.tf.static(base, 'lidar_test')
    points = read_xyz(cloud) @ extrinsic[:3, :3].T + extrinsic[:3, 3]
    cfg = rig.node.config.value
    expected = protocol.voxel_downsample(
        points.astype(np.float32), cfg.lidar_voxel, cfg.lidar_max_points
    )
    assert got[protocol.STREAM_LIDAR][-1] == protocol.pack_points(expected)


@pytest.mark.parametrize('big', [False, True])
def test_camera_frames_are_the_driver_jpeg_or_its_shrunk_copy(rig, pub, big):
    """A small driver JPEG is sent as is, a big one as Streams.shrink makes it."""
    camera = pub(CompressedImage, CAMERA, SENSOR)
    rng = default_rng(5)
    size = (720, 1280, 3) if big else (120, 160, 3)
    image = rng.integers(0, 255, size, dtype=np.uint8)
    jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
    assert (len(jpeg) > rig.node.config.value.camera_max_bytes) == big
    sock = hello(rig, {'camera': True})
    got: dict = {}
    reassembler = protocol.Reassembler()

    def sent():
        camera.publish(CompressedImage(format='jpeg', data=jpeg))
        rig.send(sock, {'t': 'ping', 'ts': 0})  # the session stays alive however slow
        return protocol.STREAM_CAMERA in streams_of(rig, sock, got, reassembler)

    assert wait_until(rig, sent)
    expected = rig.node.streams.shrink(jpeg) if big else jpeg
    assert got[protocol.STREAM_CAMERA][-1] == expected
    shape = cv2.imdecode(np.frombuffer(expected, dtype=np.uint8), cv2.IMREAD_COLOR).shape
    assert shape == ((360, 640, 3) if big else (120, 160, 3))  # camera_max_width 640
