"""TfReader: /tf queued on a node no executor spins, taken into the buffer at each lookup."""

from __future__ import annotations

import time

from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from tf2_msgs.msg import TFMessage

from dharma_utils.ros import compat
from dharma_utils.ros.qos import LATCHED
from pashupati_fleet.utils.tf_reader import TfReader


@pytest.fixture
def nodes():
    compat.init()
    node = rclpy.create_node('tf_reader_test')
    helper = rclpy.create_node('tf_reader_test_helper')
    yield node, helper
    node.destroy_node()
    helper.destroy_node()
    compat.try_shutdown()


def transform(helper, parent: str, child: str, x: float) -> TransformStamped:
    t = TransformStamped()
    t.header.stamp = helper.get_clock().now().to_msg()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.rotation.w = x, 1.0
    return t


def matched(pub) -> bool:
    end = time.monotonic() + 5.0
    while pub.get_subscription_count() < 1 and time.monotonic() < end:
        time.sleep(0.05)
    return pub.get_subscription_count() >= 1


def lookup(reader, target, source):
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        found = reader.lookup(target, source)
        if found is not None:
            return found
        time.sleep(0.05)
    return None


def test_lookup_takes_the_queued_transforms(nodes):
    node, helper = nodes
    reader = TfReader(node)
    assert not list(node.subscriptions)  # nothing on the spun node
    dynamic = helper.create_publisher(TFMessage, '/tf', 100)
    static = helper.create_publisher(TFMessage, '/tf_static', LATCHED)
    assert matched(dynamic) and matched(static)
    assert reader.lookup('map', 'base_link') is None and reader.error
    static.publish(TFMessage(transforms=[transform(helper, 'base_link', 'camera', 0.2)]))
    for _ in range(50):  # 0.5 s of /tf nobody spins for
        dynamic.publish(TFMessage(transforms=[transform(helper, 'map', 'odom', 1.0)]))
        dynamic.publish(TFMessage(transforms=[transform(helper, 'odom', 'base_link', 0.5)]))
        time.sleep(0.01)
    found = lookup(reader, 'map', 'base_link')
    assert found is not None and found.matrix[0, 3] == pytest.approx(1.5)
    assert 0.0 <= found.age < 3.0
    camera = lookup(reader, 'map', 'camera')
    assert camera is not None and camera.matrix[0, 3] == pytest.approx(1.7)
    reader.destroy()
