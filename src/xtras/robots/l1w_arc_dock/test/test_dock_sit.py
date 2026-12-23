"""dock_sit stillness check and REMOTE -> SDK flip (needs the ROS env for the node module import)."""
import threading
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


class StandDog:
    """The dog refuses stand_up until `accepts_at`, then reports 'move' at the next sample."""

    def __init__(self, accepts_at, stop_ago=0.0):
        now = time.monotonic()
        self.stand_cli, self.accepts_at, self.asks = 'stand', now + accepts_at, 0
        self.sit_deadline, self.stand_after, self.stop_t = 8.0, 1.0, now - stop_ago
        self.control_mode, self.control_mode_t = 'emergency_stop', now
        self.get_logger = lambda: NS(info=print, error=print)

    def trigger(self, cli, timeout=3.0):
        self.asks += 1
        now = time.monotonic()
        self.control_mode = 'move' if now >= self.accepts_at else 'emergency_stop'
        self.control_mode_t = now + 0.6                    # next 1 Hz diagnostics sample
        return True, 'sent'


def test_stand_waits_after_stop_then_retries():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = StandDog(accepts_at=1.5)                      # refuses right after the motor stop
    t0 = time.monotonic()
    res = DockSupportNode.srv_stand(dog, None, NS(success=None, message=''))
    assert res.success and dog.control_mode == 'move'
    assert time.monotonic() - t0 >= 1.0                 # waited stand_after first
    assert dog.asks == 2                                # first refused, second stood


def test_stand_gives_up_within_deadline():
    from l1w_arc_dock.dock_support_node import DockSupportNode
    dog = StandDog(accepts_at=99, stop_ago=99)          # long after the stop: no wait
    t0 = time.monotonic()
    res = DockSupportNode.srv_stand(dog, None, NS(success=None, message=''))
    assert not res.success and dog.asks >= 2
    assert time.monotonic() - t0 < dog.sit_deadline + 0.5


class HomeDog:
    """go_home fake: navigation and docking answer like the stack, on a background clock."""

    def __init__(self, planner_ok=False, nav_end=8, dock_end=8):   # 8 = GOAL_REACHED / DOCKED
        from l1w_arc_dock.dock_support_node import DockSupportNode
        self.N = DockSupportNode
        self.goto_cli, self.path_cli, self.nav_start_cli = 'goto', 'path', 'start'
        self.nav_stop_cli, self.plan_cancel_cli = 'stop', 'pcancel'
        self.dock_cli, self.dock_cancel_cli = 'dock', 'dcancel'
        self.predock, self.home_nav_timeout, self.home_dock_timeout = [-0.55, 0.0, 0.0], 5.0, 5.0
        self.home_cancel, self.lock = threading.Event(), threading.Lock()
        self.nav_state, self.nav_msg, self.nav_t = 8, '', time.monotonic()   # stale: last run
        self.nav_left, self.home_handoff = 2.0, 0.4          # far from the pre-dock pose
        self.dock_state, self.calls, self.phases = 0, [], []
        self.planner_ok, self.nav_end, self.dock_end = planner_ok, nav_end, dock_end
        self.map_pose = lambda: (2.0, 1.0, 0.5)
        self.home_arrive = 0.6
        self.near_predock = lambda: self.N.near_predock(self)
        self.predock_pose = lambda: self.predock
        self.home_drive = lambda: self.N.home_drive(self)
        self.home_wait = lambda *a: self.N.home_wait(self, *a)
        self.home_phase = lambda phase, msg: self.phases.append(phase)

    def later(self, steps):
        def run():
            for attr, value in steps:
                time.sleep(0.3)
                setattr(self, attr, value)
                self.nav_t = time.monotonic()
        threading.Thread(target=run, daemon=True).start()

    def trigger(self, cli, timeout=3.0, req=None):
        self.calls.append(cli)
        if cli == 'goto' and not self.planner_ok:
            return False, 'map not usable'
        if cli in ('start', 'goto'):
            self.later([('nav_state', 2), ('nav_state', self.nav_end)])
        if cli == 'dock':
            self.later([('dock_state', 1), ('dock_state', self.dock_end)])
        return True, 'ok'


def test_go_home_straight_path_then_docks():
    dog = HomeDog()
    dog.N.home_run(dog)
    assert dog.calls[:6] == ['goto', 'path', 'start', 'pcancel', 'stop', 'dock']
    assert dog.phases == ['navigating', 'navigating', 'docking', 'docked']


def test_go_home_navigation_failure_stops_and_reports():
    dog = HomeDog(nav_end=9)                               # FAILED
    dog.N.home_run(dog)
    assert 'dock' not in dog.calls and dog.phases[-1] == 'failed'
    assert 'stop' in dog.calls


def test_go_home_cancel_while_navigating():
    dog = HomeDog(nav_end=2)                               # never arrives
    threading.Timer(0.8, dog.home_cancel.set).start()
    dog.N.home_run(dog)
    assert dog.phases[-1] == 'cancelled' and 'dock' not in dog.calls


def test_go_home_uses_the_planner_when_it_plans():
    dog = HomeDog(planner_ok=True)
    dog.N.home_run(dog)
    assert dog.calls[:4] == ['goto', 'pcancel', 'stop', 'dock'] and dog.phases[-1] == 'docked'

def test_go_home_hands_over_to_docking_when_close_without_goal_reached():
    dog = HomeDog(nav_end=3)                               # stays APPROACHING (replanning)
    real = dog.later

    def later(steps):
        if steps and steps[0] == ('nav_state', 2):
            steps = steps + [('nav_left', 0.3)]            # crept within the handoff distance
        real(steps)
    dog.later = later
    t0 = time.monotonic()
    dog.N.home_run(dog)
    assert 'dock' in dog.calls and dog.phases[-1] == 'docked'
    assert time.monotonic() - t0 < 4.0                     # did not wait for the nav timeout

def test_perception_on_only_for_the_last_metres_home():
    from l1w_arc_dock.dock_support_node import DockSupportNode as N
    pub = NS(published=[], publish=lambda m: pub.published.append(m.data))
    node = NS(lock=threading.Lock(), dock_state=0, perception_states={1, 2, 3}, home_pub=pub,
              nav_left=12.0, home_perception_range=3.0, tag_needed=False,
              get_logger=lambda: NS(info=lambda *_: None, error=lambda *_: None))
    node.update_perception = lambda: N.update_perception(node)
    N.home_phase(node, 'navigating', 'planner')
    assert not node.want_perception and '"navigating"' in pub.published[-1]   # still far
    N.on_nav(node, NS(state=2, message='', remaining=2.5))
    assert node.want_perception                                            # within 3 m
    N.home_phase(node, 'failed', 'x')
    assert not node.want_perception
    node.dock_state = 2                                                    # docking: always on
    N.on_nav(node, NS(state=0, message='', remaining=50.0))
    assert node.want_perception

def test_go_home_forgets_the_last_remaining():
    dog = HomeDog(nav_end=9)
    dog.nav_left = 0.0                                     # INACTIVE follower from before
    seen = []
    dog.home_phase = lambda phase, msg: seen.append((phase, dog.nav_left))
    dog.N.home_run(dog)
    assert seen[0] == ('navigating', float('inf'))

def test_go_home_inactive_at_the_pre_dock_pose_docks():
    dog = HomeDog(nav_end=0)                               # planner ARRIVED, follower INACTIVE
    dog.map_pose = lambda: (-0.50, 0.05, 0.0)              # 7 cm from the pre-dock pose
    dog.N.home_run(dog)
    assert 'dock' in dog.calls and dog.phases[-1] == 'docked'


def test_go_home_inactive_far_away_fails():
    dog = HomeDog(nav_end=0)                               # stopped from outside, 2.6 m away
    dog.N.home_run(dog)
    assert 'dock' not in dog.calls and dog.phases[-1] == 'failed'