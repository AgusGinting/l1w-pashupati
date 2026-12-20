"""dock_geometry: transforms and the dharma goal derived from the dock calibration (no ROS)."""
import math

from l1w_arc_dock import dock_geometry as g


def close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(g.flatten(a), g.flatten(b)))


def test_round_trips():
    m = g.from_xyz_rpy(0.3, -0.2, 0.1, 0.4, -0.3, 1.2)
    assert close(g.multiply(m, g.inverse(m)), g.identity())
    q = g.to_xyz_quat(m)
    assert close(g.from_xyz_quat(*q), m)
    v = g.from_rows(g.T_VBASE_CAM)
    assert close(g.from_xyz_quat(*g.to_xyz_quat(v)), v, 1e-6)


def test_cam_to_dockbase():
    v = g.from_rows(g.T_VBASE_CAM)
    # docked (dockbase == vendor baselink): the dockbase sits at the vendor baselink seen from the camera
    assert close(g.cam_to_dockbase(v, g.identity()), g.inverse(v))
    d = g.from_xyz_rpy(0.7, -0.05, -0.1, 0.0, 0.0, 0.05)
    # the vendor rotation is not exactly orthonormal (calibration output): ~1e-4 residue
    assert close(g.multiply(v, g.cam_to_dockbase(v, d)), d, 1e-3)


def test_goal_params():
    p = g.from_xyz_rpy(*g.PBASE_CAM_XYZ_RPY)
    out = g.goal_params(p, g.from_rows(g.T_VBASE_CAM), g.from_rows(g.T_TAG_DOCKBASE))
    docked = out['docked']
    print('\nT_vbase_pbase (Pashupati base_link in the vendor baselink): %s' %
          ', '.join('%.4f' % v for v in out['T_vbase_pbase']))
    for name, r in (('pre-sit', out), ('docked', docked)):
        print('%-8s distance %.4f m  lateral_offset %+.4f m  yaw_offset %+.2f deg  axis %s'
              % (name, r['distance'], r['lateral_offset'], r['yaw_offset_deg'], r['normal_axis']))
    assert 0.5 < out['distance'] < 0.85
    assert abs(out['lateral_offset']) < 0.1
    assert abs(out['yaw_offset_deg']) < 10.0
    # pre-sit is presit_dx closer to the tag than docked
    assert math.isclose(docked['distance'] - out['distance'], 0.055, abs_tol=0.01)
