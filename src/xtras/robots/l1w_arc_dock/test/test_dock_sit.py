"""dock_sit stillness check and REMOTE -> SDK flip (needs the ROS env for the node module import)."""
import time
from types import SimpleNamespace as NS


def twist(vx=0.0, vy=0.0, wx=0.0, wy=0.0, wz=0.0):
    return NS(linear=NS(x=vx, y=vy, z=0.0), angular=NS(x=wx, y=wy, z=wz))


def test_motion_of():
    from l1w_arc_dock.dock_support_node import motion_of
    assert motion_of(twist()) == 0.0
    assert motion_of(twist(vx=0.01, wz=0.05)) == 0.05
    assert motion_of(twist(vy=-0.03)) == 0.03
    assert motion_of(twist(wx=0.004, wy=-0.002)) == 0.004


class FakeDog:
    """Stands in for DockSupportNode: the dog switches to SDK only after `sdk_works_after` asks."""

    def __init__(self, sdk_works_after=1):
        self.remote_cli, self.sdk_cli = 'remote', 'sdk'
        self.flip_gap = 0.0
        self.function_mode, self.function_mode_t = 'sdk', 0.0
        self.asks, self.sdk_works_after = 0, sdk_works_after

    def trigger(self, cli, timeout=3.0):
        if cli == 'remote':
            self.function_mode = 'remote'
        else:
            self.asks += 1
            if self.asks >= self.sdk_works_after:
                self.function_mode = 'sdk'
        self.function_mode_t = time.monotonic() + 0.3   # next diagnostics sample
        return True, 'sent'


def test_flip_verified():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = FakeDog(sdk_works_after=2)                     # first 'sdk' ignored, as at 05:27:26
    dog.ask_sdk = lambda deadline: DockSupportNode.ask_sdk(dog, deadline)
    ok, _ = DockSupportNode.flip_to_sdk(dog, time.monotonic() + 10)
    assert ok and dog.asks == 2 and dog.function_mode == 'sdk'


def test_flip_never_back_reports_failure():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = FakeDog(sdk_works_after=99)
    dog.ask_sdk = lambda deadline: DockSupportNode.ask_sdk(dog, deadline)
    t0 = time.monotonic()
    ok, why = DockSupportNode.flip_to_sdk(dog, t0 + 6)
    assert not ok and 'remote' in why and dog.asks >= 2
    assert time.monotonic() - t0 < 7                   # bounded by the deadline


def diag(**kv):
    return NS(status=[NS(values=[NS(key=k, value=v) for k, v in kv.items()])])


def test_soft_armed_lost_only_on_stand_from_passive():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = NS(function_mode=None, function_mode_t=0.0, control_mode=None, soft_armed=True)
    for cm in ('move', 'sit_down', 'move'):            # crawl -> stand keeps it (04:40 soft)
        DockSupportNode.on_diag(dog, diag(control_mode=cm, function_mode='sdk'))
    assert dog.soft_armed and dog.function_mode == 'sdk'
    DockSupportNode.on_diag(dog, diag(control_mode='emergency_stop'))
    assert dog.soft_armed                               # sitting after the soft stop
    DockSupportNode.on_diag(dog, diag(control_mode='stand_up'))
    assert not dog.soft_armed                           # stand_up from passive (05:23 dropped)


def test_remote_outside_flip_disarms():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = NS(function_mode='sdk', function_mode_t=0.0, control_mode='move', soft_armed=True,
             flipping=True)
    DockSupportNode.on_diag(dog, diag(function_mode='remote'))   # our own flip: stays armed
    assert dog.soft_armed
    dog.flipping = False
    DockSupportNode.on_diag(dog, diag(function_mode='remote'))   # someone else's REMOTE
    assert not dog.soft_armed
