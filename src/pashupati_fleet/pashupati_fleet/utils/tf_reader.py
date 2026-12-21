"""TF lookups for the uplink that read /tf only when asked, not per message."""

# A TF listener on the node woke the executor for every /tf message (100-200 Hz), most of the
# uplink's CPU, for a pose wanted once a second. These subscriptions sit on a node no executor
# spins: DDS keeps the newest messages and lookup() takes them into the buffer first.

from __future__ import annotations

import rclpy
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformException

from dharma_utils.ros import compat
from dharma_utils.ros.convert import transform_to_matrix
from dharma_utils.ros.tf import AUTHORITY, GLOBAL_TF, GLOBAL_TF_STATIC, TfResult
from dharma_utils.ros.time import to_sec

# 1000 (the listener's 100 was enough when taken at once): ~5 s of /tf at 200 Hz between reads
DEPTH = 1000
STATIC_DEPTH = 100


def take_all(subscription):
    """Yield the queued messages of a subscription no executor spins, oldest first."""
    while True:
        with subscription.handle:
            taken = subscription.handle.take_message(subscription.msg_type, subscription.raw)
        if taken is None:
            return
        yield taken[0]


class TfReader:
    """TfCache.lookup for a node, from /tf and /tf_static taken just before each lookup."""

    def __init__(self, node, cache_sec: float = 10.0):
        self.node = node
        self.buffer = compat.tf_buffer(cache_sec)
        self.error = ''
        self.reader = rclpy.create_node(
            f'{node.get_name()}_tf',
            context=node.context,
            use_global_arguments=False,
            start_parameter_services=False,
            enable_rosout=False,
        )
        dynamic = QoSProfile(
            depth=DEPTH, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST
        )
        latched = QoSProfile(
            depth=STATIC_DEPTH,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        create = self.reader.create_subscription
        self.dynamic = create(TFMessage, GLOBAL_TF, lambda _: None, dynamic)
        self.static = create(TFMessage, GLOBAL_TF_STATIC, lambda _: None, latched)

    def take(self):
        """Move the queued transforms into the buffer."""
        for msg in take_all(self.static):
            for transform in msg.transforms:
                self.buffer.set_transform_static(transform, AUTHORITY)
        for msg in take_all(self.dynamic):
            for transform in msg.transforms:
                self.buffer.set_transform(transform, AUTHORITY)

    def lookup(self, target: str, source: str) -> TfResult | None:
        """Return target <- source at the latest common time, or None."""
        self.take()
        try:
            t = self.buffer.lookup_transform(target, source, Time())
        except TransformException as error:
            self.error = str(error)
            return None
        at = to_sec(t.header.stamp)
        now = self.node.get_clock().now().nanoseconds * 1e-9
        return TfResult(transform_to_matrix(t.transform), at, now - at)

    def destroy(self):
        """Destroy the reader node."""
        self.reader.destroy_node()
