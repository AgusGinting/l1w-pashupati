"""Geometry of the vendor dock pose for dharma docking_node (pure python, no ROS, no numpy).

Frames:
  vbase      the vendor ARC "baselink" (origin of the vendor perception output)
  cam        the front camera optical frame (same physical camera for vendor and Pashupati)
  pbase      Pashupati base_link
  dockbase   where the vendor baselink is when the robot sits docked (dock calibration)
  tag        the AprilTag on the dock

The vendor perception publishes T_vbase_dockbase. Its baselink origin is not Pashupati's
base_link, so the pose is re-anchored on the camera, which both stacks know.
"""
import math

Matrix = list  # 4x4, row-major list of 4 lists


def identity():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def from_rows(flat):
    """4x4 from 16 row-major floats."""
    if len(flat) != 16:
        raise ValueError('a 4x4 transform needs 16 values')
    return [[float(v) for v in flat[i * 4:i * 4 + 4]] for i in range(4)]


def flatten(m):
    return [v for row in m for v in row]


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(m):
    """Inverse of a rigid transform (rotation transposed)."""
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [t[0]], r[1] + [t[1]], r[2] + [t[2]], [0.0, 0.0, 0.0, 1.0]]


def translation(x, y, z):
    m = identity()
    m[0][3], m[1][3], m[2][3] = float(x), float(y), float(z)
    return m


def from_xyz_quat(x, y, z, qx, qy, qz, qw):
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n < 1e-9:
        raise ValueError('zero quaternion')
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return [
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw), x],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw), y],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy), z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def from_xyz_rpy(x, y, z, roll, pitch, yaw):
    """URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def to_xyz_quat(m):
    """(x, y, z, qx, qy, qz, qw) of a rigid transform."""
    r = m
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        qw, qx = 0.25 * s, (r[2][1] - r[1][2]) / s
        qy, qz = (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2
        qw, qx = (r[2][1] - r[1][2]) / s, 0.25 * s
        qy, qz = (r[0][1] + r[1][0]) / s, (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2
        qw, qx = (r[0][2] - r[2][0]) / s, (r[0][1] + r[1][0]) / s
        qy, qz = 0.25 * s, (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2
        qw, qx = (r[1][0] - r[0][1]) / s, (r[0][2] + r[2][0]) / s
        qy, qz = (r[1][2] + r[2][1]) / s, 0.25 * s
    return (m[0][3], m[1][3], m[2][3], qx, qy, qz, qw)


def cam_to_dockbase(T_vbase_cam, T_vbase_dockbase):
    """T_cam_dockbase: the vendor dock pose re-anchored on the camera (TF cam -> dockbase)."""
    return multiply(inverse(T_vbase_cam), T_vbase_dockbase)


def dockbase_to_tag(T_tag_dockbase):
    """T_dockbase_tag (static TF dockbase -> tag)."""
    return inverse(T_tag_dockbase)


AXES = {'x': 0, 'y': 1, 'z': 2}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def planar_goal(T_pbase_tag, axis='z'):
    """dharma goal parameters for a robot standing at T_pbase_tag (the tag seen from base_link).

    Mirrors dharma geometry.tag_pose + goal_from_tag (forward): the tag's planar pose has its
    yaw along the horizontal normal flipped toward the robot, and the docked base_link is
    tag (+) (distance, -lateral_offset, pi + yaw_offset). base_link's z is taken as up.
    """
    col = AXES[axis]
    nx, ny = T_pbase_tag[0][col], T_pbase_tag[1][col]
    length = math.hypot(nx, ny)
    if length < 0.5:
        raise ValueError(f'tag {axis} axis is not horizontal enough ({length:.2f})')
    nx, ny = nx / length, ny / length
    tx, ty = T_pbase_tag[0][3], T_pbase_tag[1][3]
    if nx * -tx + ny * -ty < 0.0:  # flip toward the robot (base_link origin)
        nx, ny = -nx, -ny
    yaw = math.atan2(ny, nx)
    # robot (0, 0, 0) expressed in the tag's planar frame
    dx, dy = -tx, -ty
    c, s = math.cos(yaw), math.sin(yaw)
    local_x, local_y = c * dx + s * dy, -s * dx + c * dy
    local_yaw = _wrap(-yaw)
    return {
        'distance': local_x,
        'lateral_offset': -local_y,
        'yaw_offset_deg': math.degrees(_wrap(local_yaw - math.pi)),
        'normal_axis': axis,
    }


def goal_params(T_pbase_cam, T_vbase_cam, T_tag_dockbase, presit_dx=0.055, axis='z'):
    """dharma goal.* for base_link at the ARC pre-sit pose (and docked, for reference).

    Pre-sit: the vendor baselink presit_dx further in along dockbase x than the calibrated
    docked pose (ARC FINE target: dockbase at x=-presit_dx in the vendor baselink).
    """
    T_vbase_pbase = multiply(T_vbase_cam, inverse(T_pbase_cam))

    def at(dx):
        T_tag_pbase = multiply(multiply(T_tag_dockbase, translation(dx, 0.0, 0.0)), T_vbase_pbase)
        return planar_goal(inverse(T_tag_pbase), axis)

    out = at(presit_dx)
    out['docked'] = at(0.0)
    out['T_vbase_pbase'] = to_xyz_quat(T_vbase_pbase)
    return out


# Calibrated values on the L1W (2026-12-20); the node takes them as parameters.
T_VBASE_CAM = [
    -0.032000308089887665, 0.24270050222011955, 0.96957333271012303, 0.14082514596425549,
    -0.99942188361686513, -0.018915968776012874, -0.028250452014003283, 0.040318709182650805,
    0.011484018969200947, -0.9699168231115578, 0.24316551660819194, -0.019618440171811968,
    0.0, 0.0, 0.0, 1.0]
T_TAG_DOCKBASE = [
    -0.0321777387, -0.9991873341, 0.0242746904, 0.0373953938,
    0.0668358634, 0.0220817961, 0.9975196066, -0.2098375007,
    -0.9972449847, 0.0337203531, 0.0660710143, 0.5941410468,
    0.0, 0.0, 0.0, 1.0]
PBASE_CAM_XYZ_RPY = (0.26072, -0.00367, 0.01389, -1.311246, 0.004059, -1.570092)
