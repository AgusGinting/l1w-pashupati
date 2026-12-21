import json
import math

import pytest

from l1w_arc_dock.seat_pose import dock_tag, seated_pose

# mall_lippo's dock tag: the map was started seated, so the seat is the map origin
MALL = {'x': 0.72531, 'y': -0.009706, 'z': 0.209066,
        'qx': 0.484612, 'qy': -0.488923, 'qz': -0.510669, 'qw': 0.515094}


def test_seat_in_front_of_the_tag_is_the_origin_of_a_map_started_seated():
    x, y, yaw = seated_pose(MALL, 0.725)
    assert abs(x) < 0.01 and abs(y + 0.01) < 0.01 and abs(yaw) < math.radians(1)


def test_a_tag_turned_90_deg_puts_the_seat_beside_it_facing_it():
    s = math.sqrt(0.5)  # the same tag yawed +90 deg about the map z axis
    qz, qw = s, s
    q = (MALL['qx'], MALL['qy'], MALL['qz'], MALL['qw'])
    turned = {  # q_yaw * q_tag
        'x': 2.0, 'y': 1.0,
        'qw': qw * q[3] - qz * q[2], 'qx': qw * q[0] - qz * q[1],
        'qy': qw * q[1] + qz * q[0], 'qz': qw * q[2] + qz * q[3],
    }
    x, y, yaw = seated_pose(turned, 0.7)
    assert abs(x - 2.0) < 0.01 and abs(y - 0.3) < 0.01 and abs(yaw - math.pi / 2) < 0.02


def test_a_tag_lying_flat_is_refused():
    with pytest.raises(ValueError):
        seated_pose({'x': 0, 'y': 0, 'qx': 0, 'qy': 0, 'qz': 0, 'qw': 1}, 0.7)


def test_dock_tag_reads_the_site_and_says_what_is_missing(tmp_path):
    (tmp_path / 'lobby').mkdir()
    (tmp_path / 'lobby' / 'tags.json').write_text(json.dumps({'charging_dock': MALL}))
    assert dock_tag(str(tmp_path), 'lobby', 'charging_dock')['x'] == MALL['x']
    with pytest.raises(ValueError, match='rekam tag dock'):
        dock_tag(str(tmp_path), 'lobby', 'other_dock')
    with pytest.raises(ValueError, match='tidak terbaca'):
        dock_tag(str(tmp_path), 'hall', 'charging_dock')
    with pytest.raises(ValueError, match='tidak ada situs'):
        dock_tag(str(tmp_path), '', 'charging_dock')
