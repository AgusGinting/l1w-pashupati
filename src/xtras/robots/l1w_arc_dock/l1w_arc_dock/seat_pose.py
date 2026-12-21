"""Where the L1W stands in the map when it sits on the dock: in front of the site's dock tag."""
import json
import math
import os


def seated_pose(tag: dict, distance: float) -> tuple:
    """Return the map (x, y, yaw) of base_link seated `distance` m in front of the tag's face.

    tag: a tags.json entry (x y z qx qy qz qw, map frame); its z axis points out of the face.
    """
    qx, qy, qz, qw = (float(tag[k]) for k in ('qx', 'qy', 'qz', 'qw'))
    nx, ny = 2.0 * (qx * qz + qw * qy), 2.0 * (qy * qz - qw * qx)  # tag z axis in the map
    norm = math.hypot(nx, ny)
    if norm < 0.5:
        raise ValueError('the dock tag does not face sideways (z axis not level)')
    nx, ny = nx / norm, ny / norm
    return float(tag['x']) + distance * nx, float(tag['y']) + distance * ny, math.atan2(-ny, -nx)


def dock_tag(sites_dir: str, site: str, frame: str) -> dict:
    """Return the site's dock tag entry; ValueError (in words for the operator) when missing."""
    if not site:
        raise ValueError('tidak ada situs aktif')
    path = os.path.join(os.path.expanduser(sites_dir), site, 'tags.json')
    try:
        with open(path) as f:
            tags = json.load(f)
    except (OSError, ValueError) as e:
        raise ValueError(f'tags situs {site} tidak terbaca: {e}') from e
    if frame not in tags:
        raise ValueError(f'situs {site} belum punya tag {frame}: rekam tag dock dulu')
    return tags[frame]
