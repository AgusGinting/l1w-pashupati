"""The handheld's docking: dock_start / dock_stop, state.docking and no moves while docked."""

from __future__ import annotations

import pytest
from std_srvs.srv import Trigger
from teleop_rig import Rig, acks_of, fake_node, wait_until

from dharma_interfaces.msg import DockingStatus
from dharma_utils.ros import LATCHED


@pytest.fixture
def dock_rig():
    """Provide a teleop node whose docking is the robot's own (docking_ns l1w/docking)."""
    r = Rig(['docking_ns:=l1w/docking'])
    yield r
    r.close()


def test_docking_reaches_the_handheld_and_holds_the_robot(dock_rig):
    """dock_start calls /l1w/docking/dock; while docked the stick is zero and nav_start refused."""
    rig = dock_rig
    dock = fake_node(rig, 'arc_dock_node', {})
    status_pub = dock.create_publisher(DockingStatus, 'l1w/docking/status', LATCHED)
    calls = []

    def on_call(name):
        def answer(_request, response):
            calls.append(name)
            response.success, response.message = True, f'{name} started'
            return response

        return answer

    dock.create_service(Trigger, 'l1w/docking/dock', on_call('dock'))
    dock.create_service(Trigger, 'l1w/docking/undock', on_call('undock'))
    a = rig.client()
    rig.send(a, {'t': 'hello'})
    welcome = next(m for m in rig.received(a) if m['t'] == 'welcome')
    assert {'dock_start', 'dock_stop'} <= set(welcome['commands'])
    assert wait_until(rig, rig.node.calls.table['dock_start'][0].service_is_ready)
    rig.send(a, {'t': 'cmd', 'id': 1, 'name': 'dock_start'})
    acks = {}
    assert wait_until(rig, lambda: acks.update(acks_of(rig, a)) or acks.get(1, {}).get('ok'))
    assert calls == ['dock']

    status_pub.publish(DockingStatus(state=DockingStatus.DOCKED, charging=True, message='full'))
    states = []

    def docked():
        states.extend(m for m in rig.received(a) if m['t'] == 'state')
        return bool(states) and (states[-1]['docking'] or {}).get('state') == 'docked'

    assert wait_until(rig, docked)
    assert states[-1]['docking'] == {'state': 'docked', 'message': 'full', 'charging': True}
    rig.twists.clear()
    rig.send(a, {'t': 'joy', 'vx': 1.0, 'vy': 0.5, 'wz': 1.0})
    assert wait_until(rig, lambda: rig.twists)
    last = rig.twists[-1]
    assert (last.linear.x, last.linear.y, last.angular.z) == (0.0, 0.0, 0.0)
    rig.send(a, {'t': 'cmd', 'id': 2, 'name': 'nav_start'})
    assert wait_until(rig, lambda: acks.update(acks_of(rig, a)) or 2 in acks)
    assert acks[2]['ok'] is False and 'undock first' in acks[2]['msg']

    rig.send(a, {'t': 'cmd', 'id': 3, 'name': 'dock_stop'})  # undocking stays allowed
    assert wait_until(rig, lambda: acks.update(acks_of(rig, a)) or acks.get(3, {}).get('ok'))
    assert calls == ['dock', 'undock']
    rig.executor.remove_node(dock)
    dock.destroy_node()
