"""SDK ("pile") mode of arc_bridge: the power sequence and the UDP replies, without ROS."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from l1w_arc_dock.arc_bridge import (  # noqa: E402
    ARC_CHARGED_EXIT, ARC_CHARGING, ARC_DOCK_CONTACT, ARC_STANDBY, PowerSequence, SdkCore)

STANDBY, CONTACT, CHARGING, FAILURE, FINISHED = 0, 1, 2, 3, 4


def test_power_on_happy_path():
    s = PowerSequence()
    assert s.request_on(0.0) == (True, '')
    assert s.step(0.1, STANDBY) == (ARC_DOCK_CONTACT, 'contact_wait', '')
    assert s.step(2.0, CONTACT) == (ARC_CHARGING, 'on_wait', '')
    assert s.step(3.0, CONTACT) == (ARC_CHARGING, 'on_wait', '')
    assert s.step(4.0, CHARGING) == (ARC_CHARGING, 'on', '')
    assert s.request_on(5.0) == (True, 'already on')
    assert s.step(60.0, CHARGING) == (ARC_CHARGING, 'on', '')


def test_contact_timeout():
    s = PowerSequence(contact_timeout=10.0)
    s.request_on(0.0)
    assert s.step(9.9, STANDBY)[1] == 'contact_wait'
    assert s.step(10.1, STANDBY) == (ARC_STANDBY, 'error', 'NO_CONTACT')
    assert s.step(11.0, STANDBY) == (ARC_STANDBY, 'error', 'NO_CONTACT')
    assert s.request_on(12.0) == (True, '')            # a retry clears the error
    assert s.step(12.1, STANDBY) == (ARC_DOCK_CONTACT, 'contact_wait', '')


def test_unknown_dock_state_counts_as_no_contact():
    s = PowerSequence(contact_timeout=1.0)
    s.request_on(0.0)
    assert s.step(0.5, None)[1] == 'contact_wait'
    assert s.step(1.5, None) == (ARC_STANDBY, 'error', 'NO_CONTACT')


def test_power_timeout():
    s = PowerSequence(power_timeout=10.0)
    s.request_on(0.0)
    s.step(1.0, CONTACT)                                # on_wait from t=1
    assert s.step(10.9, CONTACT)[1] == 'on_wait'
    assert s.step(11.1, CONTACT) == (ARC_STANDBY, 'error', 'NO_POWER')


def test_charging_lost_keeps_charging_state():
    s = PowerSequence(lost_after=3.0)
    s.request_on(0.0)
    s.step(1.0, CONTACT)
    s.step(2.0, CHARGING)
    assert s.step(5.0, CONTACT) == (ARC_CHARGING, 'on', '')     # just left CHARGING
    assert s.step(7.9, CONTACT) == (ARC_CHARGING, 'on', '')
    assert s.step(8.1, CONTACT) == (ARC_CHARGING, 'lost', '')   # > 3 s out: lost, still 7
    assert s.step(9.0, CHARGING) == (ARC_CHARGING, 'on', '')    # recovers


def test_power_off_path():
    s = PowerSequence(off_timeout=8.0)
    s.request_on(0.0)
    s.step(1.0, CONTACT)
    s.step(2.0, CHARGING)
    assert s.request_off(3.0) == (True, '')
    assert s.step(3.1, CHARGING) == (ARC_CHARGED_EXIT, 'off_wait', '')
    assert s.step(4.0, FINISHED) == (ARC_STANDBY, 'off', '')
    assert s.request_off(5.0) == (True, 'already off')


def test_power_off_timeout_still_ends_at_standby():
    s = PowerSequence(off_timeout=8.0)
    s.request_on(0.0)
    s.step(1.0, CONTACT)
    s.step(2.0, CHARGING)
    s.request_off(3.0)
    assert s.step(11.5, CHARGING) == (ARC_STANDBY, 'off', 'DOCK_DID_NOT_FINISH')


def test_power_off_while_waiting_for_contact():
    s = PowerSequence()
    s.request_on(0.0)
    s.request_off(1.0)
    assert s.step(1.1, STANDBY) == (ARC_STANDBY, 'off', '')


def test_arc_state_machine_running_refuses_and_stays_silent():
    c = SdkCore()
    assert c.tick_arc(0.0) is None                              # not checked yet: silent
    rep = c.handle({'cmd': 'power_on', 'seq': 1}, 0.0)
    assert rep['ok'] is False and rep['reason'].startswith('NOT_READY')
    c.set_publishers(2)                                         # ours + arc_state_machine
    rep = c.handle({'cmd': 'power_on', 'seq': 2}, 0.1)
    assert rep['ok'] is False and rep['reason'] == 'ARC_STATE_MACHINE_RUNNING'
    assert c.tick_arc(0.2) is None                              # never publishes over ARC
    c.set_publishers(1)                                         # ARC gone: only ours
    assert c.tick_arc(0.3) == ARC_STANDBY
    assert c.handle({'cmd': 'power_on', 'seq': 3}, 0.4)['ok'] is True
    assert c.tick_arc(0.5) == ARC_DOCK_CONTACT


def test_conflict_during_power_aborts_to_standby():
    c = SdkCore()
    c.set_publishers(1)
    c.handle({'cmd': 'power_on'}, 0.0)
    c.on_dock(CONTACT, 0.5)
    assert c.tick_arc(0.6) == ARC_CHARGING
    c.set_publishers(2)
    assert c.tick_arc(0.7) is None
    rep = c.status(None, True, '', 0.8)
    assert rep['power'] == 'error' and rep['error'] == 'ARC_STATE_MACHINE_RUNNING'


def test_status_shape_and_perception():
    c = SdkCore()
    c.set_publishers(1)
    rep = c.handle({'cmd': 'status', 'seq': 7}, 0.0)
    for key in ('ok', 'seq', 'reason', 'mode', 'online', 'dock_state', 'power', 'error',
                'arc_state_published', 'perception'):
        assert key in rep
    assert rep['mode'] == 'sdk' and rep['seq'] == 7 and rep['perception'] is None
    assert rep['online'] is False and rep['dock_state'] == 'UNKNOWN'

    c.on_dock(STANDBY, 1.0)
    assert c.handle({'cmd': 'perception', 'on': True}, 1.0)['ok'] is True
    assert c.tick_perception() == 1
    rep = c.status(None, True, '', 1.1)
    assert rep['online'] is True and rep['perception']['on'] is True
    assert rep['perception']['fresh'] is False and rep['perception']['pose'] is None

    pose = {'frame': 'baselink_dockbase', 'tag_id': 0, 'confidence': 1.0, 'stamp_ns': 123,
            'pose': {'x': 0.7, 'y': -0.05, 'z': -0.1, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0}}
    c.on_pose(pose, 2.0)
    p = c.status(None, True, '', 2.2)['perception']
    assert p['fresh'] is True and p['pose']['x'] == 0.7 and p['frame'] == 'baselink_dockbase'
    assert c.status(None, True, '', 2.6)['perception']['fresh'] is False   # > 0.5 s old
    assert c.status(None, True, '', 4.0)['online'] is False                # dock stale > 2 s


def test_perception_off_sends_standby_a_few_times():
    c = SdkCore()
    c.handle({'cmd': 'perception', 'on': True}, 0.0)
    c.handle({'cmd': 'perception', 'on': False}, 1.0)
    sent = [c.tick_perception() for _ in range(8)]
    assert sent[:5] == [0] * 5 and sent[5:] == [None] * 3


def test_bad_and_wrong_mode_requests():
    c = SdkCore()
    assert c.handle({'cmd': 'perception', 'on': 'yes'}, 0.0)['ok'] is False
    assert c.handle({'cmd': 'dock'}, 0.0)['reason'] == 'WRONG_MODE sdk'
    assert c.handle({'cmd': 'nope'}, 0.0)['reason'].startswith('UNKNOWN_CMD')


def test_stop_powers_off_and_disables_perception():
    c = SdkCore()
    c.set_publishers(1)
    c.handle({'cmd': 'perception', 'on': True}, 0.0)
    c.handle({'cmd': 'power_on'}, 0.0)
    c.on_dock(CONTACT, 0.1)
    c.tick_arc(0.2)
    rep = c.handle({'cmd': 'stop'}, 0.3)
    assert rep['power'] == 'off_wait' and c.perception_on is False
    assert c.tick_arc(0.4) == ARC_CHARGED_EXIT


def test_arc_mode_rejects_sdk_commands():
    from l1w_arc_dock.arc_bridge import Bridge
    b = Bridge.__new__(Bridge)            # no ROS: only the protocol branch is exercised
    import threading
    b.lock = threading.Lock()
    b.arc_id, b.arc_t, b.dock_id, b.op, b.phase, b.error = None, 0.0, None, None, 'idle', ''
    rep = b.handle({'cmd': 'power_on', 'seq': 4})
    assert rep['ok'] is False and rep['reason'] == 'WRONG_MODE arc' and rep['seq'] == 4
