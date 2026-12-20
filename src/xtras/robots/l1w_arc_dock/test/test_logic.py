"""Pure logic of arc_bridge and arc_dock_node (no ROS graph needed)."""
from l1w_arc_dock import arc_bridge


def test_bridge_phases():
    arc_bridge.self_test()


def test_docking_state_mapping():
    from l1w_arc_dock.arc_dock_node import charge_state, docking_state
    from dharma_interfaces.msg import DockingStatus as S

    assert docking_state('starting', 0, False, False, 'dock') == S.SEARCHING    # ARC 3 s start delay
    assert docking_state('starting', 0, False, False, 'undock') == S.UNDOCKING  # 1 s exit delay
    assert docking_state('docking', 0, False, False) == S.SEARCHING
    assert docking_state('docking', 4, False, False) == S.CENTERING
    assert docking_state('docking', 5, False, False) == S.APPROACHING
    assert docking_state('docking', 6, False, False) == S.SITTING
    assert docking_state('charging', 7, False, False) == S.CHARGING    # dock not powered yet
    assert docking_state('charging', 7, True, False) == S.DOCKED       # current flowing
    assert docking_state('undocking', 9, False, False) == S.UNDOCKING
    assert docking_state('failing', 8, False, False) == S.UNDOCKING    # ARC backs off itself
    assert docking_state('failed', 0, False, False) == S.FAILED
    assert docking_state('done', 0, False, True) == S.UNDOCKING        # control going back
    assert docking_state('done', 0, False, False) == S.IDLE
    assert charge_state(S.DOCKED) == 'charging'
    # charging = battery current, not the dock alone (old battery: BMS kept its charge MOS off)
    from l1w_arc_dock.arc_dock_node import charging_status
    hold, grace = 5.0, 15.0
    assert charging_status(False, True, 1.0, None, hold, grace) == (False, 'di dock')
    assert charging_status(True, False, None, 30.0, hold, grace)[0] is True     # no battery topic
    assert charging_status(True, True, 1.0, 30.0, hold, grace) == (True, 'di dock, mengisi')
    assert charging_status(True, True, None, 3.0, hold, grace)[1] == 'di dock, menunggu arus pengisian'
    c, m = charging_status(True, True, 40.0, 60.0, hold, grace)
    assert c is False and 'tidak menerima arus' in m
    c, m = charging_status(True, True, 40.0, 60.0, hold, grace, 46.0)
    assert c is False and 'panas 46' in m                                  # BMS over-temperature
    assert 'tidak menerima arus' in charging_status(True, True, None, 60.0, hold, grace, 30.0)[1]
    assert 'tidak menerima arus' in charging_status(True, True, None, 60.0, hold, grace,
                                                    float('nan'))[1]
    assert charge_state(S.FAILED) == 'error'
    assert charge_state(S.APPROACHING) == 'docking'
    assert charge_state(S.IDLE) == 'idle'
