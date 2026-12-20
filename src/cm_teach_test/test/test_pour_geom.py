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
