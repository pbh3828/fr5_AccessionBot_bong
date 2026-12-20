import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from cm_teach_test import funnel_geom as g

HE_T = [-28.85, -56.37, 110.73]                       # hand_eye.yaml (mm)
HE_Q = [0.497771, -0.499847, 0.497918, 0.504434]
D2C = [15.0, 0.0, 0.0]                                 # depth→color 대략값


def test_pose_roundtrip():
    p = [-623.0, -53.2, 379.4, -90.216, 0.166, 91.96]
    assert np.allclose(g.T_to_pose6(g.pose6_to_T(p)), p, atol=1e-6)


def test_camera_looks_along_flange_z():
    T = g.T_from_quat(HE_T, HE_Q) @ g.T_link_opt(D2C)
    assert T[:3, 2] @ np.array([0, 0, 1]) > 0.999        # 광학 z(앞) = flange +z


def _camera_sees(flange_pose, T_base_marker):
    """가짜 카메라: 주어진 마커를 광학 좌표계에서 본 자세."""
    T_base_opt = g.pose6_to_T(flange_pose) @ g.T_from_quat(HE_T, HE_Q) @ g.T_link_opt(D2C)
    return np.linalg.inv(T_base_opt) @ T_base_marker


def test_marker_roundtrip():
    flange = [-400.0, 100.0, 380.0, 180.0, 0.0, 30.0]  # 그리퍼가 아래를 봄
    T_bm = g.pose6_to_T([-410.0, 160.0, 220.0, 0.0, 0.0, 75.0])
    T_om = _camera_sees(flange, T_bm)
    rv = Rotation.from_matrix(T_om[:3, :3]).as_rotvec()
    got = g.marker_in_base(flange, g.T_from_quat(HE_T, HE_Q), g.T_link_opt(D2C),
                           g.T_from_rvec(rv, T_om[:3, 3]))
    assert np.allclose(got, T_bm, atol=1e-6)
    x, y, z, yaw = g.planar(got)
    assert (x, y, z) == pytest.approx((-410.0, 160.0, 220.0)) and yaw == pytest.approx(75.0)


def test_correct_pose_follows_marker():
    ref = (-400.0, 150.0, 220.0, 90.0)
    grasp = [-400.0, 150.0, 290.0, 180.0, 0.0, 0.0]     # 마커 바로 위
    side = [-380.0, 150.0, 290.0, 180.0, 0.0, 0.0]      # 마커에서 +x 20mm
    new = (-390.0, 160.0, 220.0, 100.0)                  # 10mm, 10mm 이동, 10° 회전
    g2 = g.correct_pose(grasp, ref, new)
    assert g2[:3] == pytest.approx([-390.0, 160.0, 290.0])
    s2 = g.correct_pose(side, ref, new)
    d = math.radians(10)
    assert s2[:2] == pytest.approx([-390.0 + 20 * math.cos(d), 160.0 + 20 * math.sin(d)])
    # 손목도 같이 10° 돈다
    R0 = g.pose6_to_T(grasp)[:3, :3]
    R1 = g.pose6_to_T(g2)[:3, :3]
    ang = Rotation.from_matrix(R1 @ R0.T).as_rotvec()
    assert ang == pytest.approx([0, 0, d], abs=1e-9)
    assert g.correct_pose(grasp, ref, ref) == pytest.approx(grasp)


def test_wrap_and_grasp_percent():
    assert g.wrap_deg(190) == pytest.approx(-170)
    assert g.grasp_percent(10.0) == 17                   # 폭 10mm -> 8mm 명령
    assert g.grasp_percent(29.3) == 64


def test_fold_deg_square_handle():
    assert abs(g.fold_deg(80.0, 90) - (-10.0)) < 1e-9
    assert abs(g.fold_deg(-50.0, 90) - 40.0) < 1e-9
    assert abs(g.fold_deg(30.0, 90) - 30.0) < 1e-9
    assert abs(g.fold_deg(190.0, 0) - (-170.0)) < 1e-9
