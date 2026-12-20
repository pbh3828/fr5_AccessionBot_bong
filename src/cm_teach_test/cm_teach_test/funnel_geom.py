"""깔때기 마커 → 로봇 좌표 계산 (ROS·카메라 없이 시험 가능한 순수 함수).

좌표계 (모두 mm):
  base    로봇 바닥 (컨트롤러 user 0)
  flange  손목 판 (컨트롤러 tool 0). GetActualTCPPose(0) 값
  link    D435 camera_link (x 앞, y 왼쪽, z 위). hand_eye.yaml 의 child_frame
  opt     D435 컬러 광학 좌표계 (x 오른쪽, y 아래, z 앞). OpenCV solvePnP 결과의 기준
  marker  ArUco 마커 (가운데 원점, z 는 마커 면에서 카메라 쪽)

FAIRINO 자세 (x, y, z, rx, ry, rz) 의 회전은 R = Rz(rz)·Ry(ry)·Rx(rx) 이다
(이전 프로젝트 RT-13 결과: 회전 오차 0.0005°. scipy 'xyz' 고정축과 같은 뜻).
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

# camera_link → 컬러 광학 좌표계의 회전 (realsense-ros 와 같은 규칙)
R_LINK_OPT = np.array([[0.0, 0.0, 1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, -1.0, 0.0]])


def pose6_to_T(p):
    """(x, y, z mm, rx, ry, rz deg) -> 4x4."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('xyz', p[3:6], degrees=True).as_matrix()
    T[:3, 3] = p[:3]
    return T


def T_to_pose6(T):
    rx, ry, rz = Rotation.from_matrix(T[:3, :3]).as_euler('xyz', degrees=True)
    return [float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), float(rx), float(ry), float(rz)]


def T_from_quat(t_mm, quat_xyzw):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(quat_xyzw).as_matrix()
    T[:3, 3] = t_mm
    return T


def T_link_opt(depth_to_color_t_mm=(0.0, 0.0, 0.0)):
    """camera_link → 컬러 광학. 인자는 깊이 광학 좌표계에서 본 컬러 원점 위치(mm).

    RealSense 외부값 t 를 그대로 넣으면 안 된다: 컬러 원점 = -Rᵀ·t (rs_marker.D435 가 계산).
    D435 는 대략 (-15, 0, 0)mm (컬러 렌즈가 깊이 원점에서 camera_link +y 쪽).
    """
    T = np.eye(4)
    T[:3, :3] = R_LINK_OPT
    T[:3, 3] = R_LINK_OPT @ np.asarray(depth_to_color_t_mm, float)
    return T


def T_from_rvec(rvec, tvec_mm):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(np.asarray(rvec, float).reshape(3)).as_matrix()
    T[:3, 3] = np.asarray(tvec_mm, float).reshape(3)
    return T


def marker_in_base(flange_pose6, T_flange_link, T_lo, T_opt_marker):
    return pose6_to_T(flange_pose6) @ T_flange_link @ T_lo @ T_opt_marker


def planar(T):
    """마커 자세 -> (x, y, z, yaw_deg). yaw = 마커 x 축을 바닥 면에 눕힌 방향."""
    x_axis = T[:3, 0]
    yaw = math.degrees(math.atan2(x_axis[1], x_axis[0]))
    return float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), yaw


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def fold_deg(a, sym_deg):
    """대칭 물체의 회전 차이를 가장 작은 쪽으로. 정사각형 손잡이 sym=90 이면 -45~45°.
    sym_deg 가 0 이하면 그대로 (-180~180°)."""
    if sym_deg <= 0:
        return wrap_deg(a)
    return (a + sym_deg / 2.0) % sym_deg - sym_deg / 2.0


def correct_pose(taught_pose6, ref, new):
    """기준 마커(ref)에서 찍은 자세를 새 마커(new) 기준으로 옮긴다.

    ref, new: (x, y, z, yaw_deg). 바닥 면 위의 이동(x, y)과 z 축 회전(yaw)만 반영하고,
    높이와 기울기는 찍은 값을 그대로 둔다 (깔때기는 늘 같은 높이의 튜브 위에 있다).
    """
    dyaw = math.radians(wrap_deg(new[3] - ref[3]))
    c, s = math.cos(dyaw), math.sin(dyaw)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    T = pose6_to_T(taught_pose6)
    p = T[:3, 3].copy()
    p[:2] -= np.array(ref[:2])
    p = Rz @ p
    p[:2] += np.array(new[:2])
    out = np.eye(4)
    out[:3, :3] = Rz @ T[:3, :3]
    out[:3, 3] = p
    return T_to_pose6(out)


def offset_z(pose6, dz_mm):
    p = list(pose6)
    p[2] += dz_mm
    return p


def median_pose(Ts):
    """여러 장의 마커 자세 -> 위치는 중앙값, 방향은 평균."""
    pos = np.median(np.array([T[:3, 3] for T in Ts]), axis=0)
    rot = Rotation.from_matrix(np.array([T[:3, :3] for T in Ts])).mean().as_matrix()
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = pos
    return T


def grasp_percent(width_mm, squeeze_mm=2.0, min_mm=1.09, max_mm=41.79):
    """잡을 폭(mm) -> 그리퍼 % (폭보다 squeeze_mm 좁게 명령해서 힘으로 잡는다)."""
    pct = (width_mm - squeeze_mm - min_mm) / (max_mm - min_mm) * 100.0
    return int(round(max(0.0, min(100.0, pct))))
