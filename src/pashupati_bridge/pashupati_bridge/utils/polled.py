"""Entities kept out of the executor's wait set while they cannot be ready, or until read."""

# Each wake-up of the rclpy executor rebuilds its wait set over every entity of the node
# (about 1 ms on the Jetson): docking, navigation status, cmd_vel and /tf at 20-40 Hz each cost
# that for a state message sent at 10 Hz. A polled subscription's event handlers must be in
# its group too (poll() moves both): they share the rmw listener and, left in the wait set,
# wake the executor on every message with nothing to take (a busy loop).

from __future__ import annotations

from rclpy.callback_groups import CallbackGroup, ReentrantCallbackGroup


class Polled(CallbackGroup):
    """A callback group the executor never waits on: take() runs its callbacks."""

    def can_execute(self, entity) -> bool:
        """Keep the entity out of the executor's wait set."""
        return False

    def beginning_execution(self, entity) -> bool:
        """Never start an execution from the executor."""
        return False

    def ending_execution(self, entity) -> None:
        """Release nothing."""


class WhilePending(ReentrantCallbackGroup):
    """Service clients waited on only while a request is pending (the node spins one thread)."""

    def can_execute(self, entity) -> bool:
        """An idle client can never be ready: keep it out of the wait set."""
        return bool(getattr(entity, '_pending_requests', True))


def poll(sub, group: Polled):
    """Move an existing subscription and its event handlers into group; return sub."""
    for entity in (sub, *sub.event_handlers):
        entity.callback_group = group
    return sub


def take(sub) -> None:
    """Run sub's callback on every message waiting for it, oldest first."""
    while True:
        with sub.handle:
            taken = sub.handle.take_message(sub.msg_type, sub.raw)
        if taken is None:
            return
        sub.callback(taken[0])
