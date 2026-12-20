"""dock_sit stillness check (needs the ROS env for the node module import)."""
from types import SimpleNamespace as NS


def twist(vx=0.0, vy=0.0, wx=0.0, wy=0.0, wz=0.0):
    return NS(linear=NS(x=vx, y=vy, z=0.0), angular=NS(x=wx, y=wy, z=wz))


def test_motion_of():
    from l1w_arc_dock.dock_support_node import motion_of
    assert motion_of(twist()) == 0.0
    # the hard drops at 03:35-03:38 had a yaw rate of 0.044-0.073 rad/s with |v| < 0.02 m/s
    assert motion_of(twist(vx=0.01, wz=0.05)) == 0.05
    assert motion_of(twist(vy=-0.03)) == 0.03
    assert motion_of(twist(wx=0.004, wy=-0.002)) == 0.004
