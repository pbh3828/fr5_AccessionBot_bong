"""가짜 카메라 영상(알려진 자세로 마커를 그린 것)에서 자세를 되찾는지."""
import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from cm_teach_test import rs_marker

K = np.array([[910.0, 0, 640.0], [0, 910.0, 360.0], [0, 0, 1]])
DIST = np.zeros(5)
SIZE = 8.0


def render(T_opt_marker, marker_id=2, px=600):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    m = cv2.aruco.generateImageMarker(d, marker_id, px)
    pad = px // 3                                        # 흰 여백
    src = np.full((px + 2 * pad, px + 2 * pad), 255, np.uint8)
    src[pad:pad + px, pad:pad + px] = m
    h = SIZE / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]])
    rvec = Rotation.from_matrix(T_opt_marker[:3, :3]).as_rotvec()
    img_pts, _ = cv2.projectPoints(obj, rvec, T_opt_marker[:3, 3], K, DIST)
    src_pts = np.float32([[pad, pad], [pad + px, pad], [pad + px, pad + px], [pad, pad + px]])
    H = cv2.getPerspectiveTransform(src_pts, img_pts.reshape(4, 2).astype(np.float32))
    img = cv2.warpPerspective(src, H, (1280, 720), borderValue=170)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


class FakeCam:
    def __init__(self, img):
        self.img, self.K, self.dist, self.d2c_mm = img, K, DIST, np.array([15.0, 0, 0])

    def frames(self, n):
        return [self.img] * n


@pytest.mark.parametrize('yaw', [0.0, 35.0, -80.0, 120.0])
@pytest.mark.parametrize('tilt', [0.0, 8.0, 15.0])
def test_look_recovers_pose(yaw, tilt):
    T = np.eye(4)
    # 카메라 앞 150mm, 살짝 기울고 z 축으로 yaw 만큼 돈 마커 (마커 z 가 카메라 쪽)
    T[:3, :3] = (Rotation.from_euler('x', 180, degrees=True)
                 * Rotation.from_euler('z', yaw, degrees=True)
                 * Rotation.from_euler('y', tilt, degrees=True)).as_matrix()
    T[:3, 3] = [12.0, -5.0, 150.0]
    res = rs_marker.look(FakeCam(render(T)), 2, SIZE, 5)
    assert res['n_ok'] == 5
    got = res['T_opt_marker']
    # 작은 평면 마커는 기울기 부호를 헷갈릴 수 있다(IPPE 모호성). 그래서 계산은
    # 화면 방향 위치(x, y)와 화면 안 회전만 쓴다. 깊이(z)는 높이 확인용이라 조금 느슨하게.
    assert np.allclose(got[:2, 3], T[:2, 3], atol=0.5)
    assert abs(got[2, 3] - T[2, 3]) < 3.0
    a = lambda M: np.degrees(np.arctan2(M[1, 0], M[0, 0]))  # noqa: E731
    assert abs((a(got) - a(T) + 180) % 360 - 180) < 1.0


def test_look_ignores_other_ids():
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('x', 180, degrees=True).as_matrix()
    T[:3, 3] = [0, 0, 150.0]
    res = rs_marker.look(FakeCam(render(T, marker_id=1)), 2, SIZE, 3)
    assert res['n_ok'] == 0 and res['T_opt_marker'] is None


def test_end_to_end_marker_in_base():
    """로봇 자세 + 핸드아이 + 가짜 영상 -> 마커의 로봇 좌표 (funnel_pick.measure)."""
    from cm_teach_test import funnel_geom as g
    from cm_teach_test import funnel_pick
    he = {'translation_mm': [-28.85, -56.37, 110.73],
          'quat_xyzw': [0.497771, -0.499847, 0.497918, 0.504434]}
    flange = [-450.0, 120.0, 400.0, 180.0, 0.0, 40.0]          # 그리퍼가 아래를 봄
    cam = FakeCam(None)
    T_base_opt = (g.pose6_to_T(flange) @ g.T_from_quat(he['translation_mm'], he['quat_xyzw'])
                  @ g.T_link_opt(cam.d2c_mm))
    # 마커: 카메라 바로 아래 근처, 바닥과 평행, yaw 70°
    below = T_base_opt @ np.array([5.0, -8.0, 150.0, 1.0])
    T_bm = g.pose6_to_T([below[0], below[1], below[2], 0.0, 0.0, 70.0])
    cam.img = render(np.linalg.inv(T_base_opt) @ T_bm)

    class FakeIo:
        def tcp_pose(self):
            return flange

    data = {'hand_eye': he, 'vision': {'marker_id': 2, 'marker_size_mm': SIZE,
                                       'frames': 5, 'min_ok': 3}}
    m, _ = funnel_pick.measure(FakeIo(), cam, data, None)
    assert m[0] == pytest.approx(below[0], abs=0.5)
    assert m[1] == pytest.approx(below[1], abs=0.5)
    assert m[2] == pytest.approx(below[2], abs=3.0)
    assert m[3] == pytest.approx(70.0, abs=1.0)
