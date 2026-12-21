import math

import numpy as np

from cm_teach_test import pour_geom as pg

GRASP = [-649.726, -53.761, 161.181, -91.993, -1.96, 92.027]
TILT = [-25.246, 643.333, 416.519, 179.836, 2.593, -2.664]
LIFT = [-30.232, 564.109, 425.302, -91.994, -1.959, 2.029]


def test_mouth_stays_and_angle_matches():
    up = pg.tube_up_in_tool(GRASP)
    m0 = pg.mouth_world(TILT, up)
    for a in (30, 45, 60, 90, 110, 130):
        p = pg.pour_pose(TILT, up, a)
        assert np.allclose(pg.mouth_world(p, up), m0, atol=1e-6)
        assert abs(pg.tube_angle_deg(p, up) - a) < 1e-6


def test_lift_is_upright_and_grasp_upright():
    up = pg.tube_up_in_tool(GRASP)
    assert pg.tube_angle_deg(GRASP, up) < 1e-6
    assert pg.tube_angle_deg(LIFT, up) < 2.0


def test_angle_steps():
    s = pg.angle_steps(45, 90, 5)
    assert len(s) == 9 and abs(s[-1] - 90) < 1e-9 and abs(s[0] - 50) < 1e-9
    assert pg.angle_steps(45, 47, 5) == [47.0]


TABLE = [[80, 25.0], [81, 23.1], [82, 20.9], [83, 18.25], [84, 15.5],
         [85, 12.25], [86, 10.0], [88, 5.25], [90, 3.0]]


def test_angle_for_volume():
    import pytest
    assert abs(pg.angle_for_volume(TABLE, 25, 4.1) - 82.0) < 1e-6      # 남을 양 20.9
    a = pg.angle_for_volume(TABLE, 22, 3)                               # 19 남음 → 82~83 사이
    assert 82 < a < 83
    assert abs(pg.angle_for_volume(TABLE, 15.5, 10.25) - 88.0) < 1e-6
    with pytest.raises(ValueError):
        pg.angle_for_volume(TABLE, 30, 2)        # 28 남겨야 하는데 80° 에서 이미 25
    with pytest.raises(ValueError):
        pg.angle_for_volume(TABLE, 10, 8)        # 2 남겨야 하는데 90° 에서도 3
