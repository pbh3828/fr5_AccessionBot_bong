"""따르기 자세 계산 (순수 함수, 로봇 없이 시험 가능).

튜브를 옆에서 잡은 채로, 튜브 입구(mouth)를 축으로 기울인 자세를 만든다.
  - 그리퍼 잡는 점 = 플랜지 + grip_mm * (툴 z)            (그리퍼 길이, 기본 148mm)
  - 입구          = 잡는 점 + mouth_mm * (툴 좌표의 '튜브 위쪽' 방향)
  - '튜브 위쪽'은 튜브를 세워서 잡은 자세(GRASP)에서 바닥의 +Z 를 툴 좌표로 바꾼 것
기준 자세(찍은 TILT)의 입구를 그대로 두고, 튜브 각도(세운 것 = 0°)만 바꾼다.
FAIRINO 자세 회전은 R = Rz·Ry·Rx (scipy 'xyz', funnel_geom 과 같다).
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from cm_teach_test.funnel_geom import pose6_to_T, T_to_pose6

Z = np.array([0.0, 0.0, 1.0])


def tube_up_in_tool(grasp_pose6):
    """튜브를 세워 잡은 자세 -> 툴 좌표에서 본 튜브 위쪽(입구 쪽) 단위 벡터."""
    R = pose6_to_T(grasp_pose6)[:3, :3]
    return R.T @ Z


def mouth_world(pose6, up_tool, grip_mm=148.0, mouth_mm=20.0):
    T = pose6_to_T(pose6)
    return T[:3, 3] + T[:3, :3] @ (np.array([0.0, 0.0, grip_mm]) + mouth_mm * up_tool)


def tube_angle_deg(pose6, up_tool):
    """튜브가 수직에서 기울어진 각도 (0 = 세움, 90 = 수평)."""
    t = pose6_to_T(pose6)[:3, :3] @ up_tool
    return math.degrees(math.acos(max(-1.0, min(1.0, float(t @ Z)))))


def pour_pose(tilt_pose6, up_tool, angle_deg, grip_mm=148.0, mouth_mm=20.0):
    """찍은 TILT 자세의 입구를 축으로, 튜브 각도가 angle_deg 인 자세 (x,y,z,rx,ry,rz)."""
    T = pose6_to_T(tilt_pose6)
    R, p = T[:3, :3], T[:3, 3]
    m = mouth_world(tilt_pose6, up_tool, grip_mm, mouth_mm)
    t = R @ up_tool
    k = np.cross(t, Z)
    if np.linalg.norm(k) < 1e-6:
        raise ValueError('TILT 자세의 튜브가 수직이라 기울일 방향을 알 수 없어요')
    k /= np.linalg.norm(k)
    a = math.radians(tube_angle_deg(tilt_pose6, up_tool) - angle_deg)   # 양수 = 세우는 쪽
    Rk = Rotation.from_rotvec(k * a).as_matrix()
    out = np.eye(4)
    out[:3, :3] = Rk @ R
    out[:3, 3] = m + Rk @ (p - m)
    return T_to_pose6(out)


def angle_steps(a_from, a_to, step_deg=5.0):
    """a_from -> a_to 를 step 간격으로 (끝 포함, 시작 제외)."""
    n = max(1, int(math.ceil(abs(a_to - a_from) / step_deg - 1e-9)))
    return [a_from + (a_to - a_from) * i / n for i in range(1, n + 1)]


def angle_for_volume(table, have_ml, pour_ml):
    """따를 양 -> 각도. table = [[각도, 그 각도에서 튜브에 남는 양], ...] (12-21 물 시험).

    기울인 튜브는 그 각도에 맞는 양만 남기고 나머지를 쏟는다 → 남아야 할 양(have - pour)이
    되는 각도를 표에서 선형으로 찾는다. 표 밖이면 ValueError.
    """
    pts = sorted((float(a), float(v)) for a, v in table)
    target = float(have_ml) - float(pour_ml)
    if pour_ml <= 0:
        raise ValueError('따를 양은 0보다 커야 해요')
    hi_v, lo_v = pts[0][1], pts[-1][1]
    if target > hi_v:
        raise ValueError(f'튜브 {have_ml:g}mL 에서 {pour_ml:g}mL 는 너무 적어요. '
                         f'{pts[0][0]:g}° 에서 이미 {have_ml - hi_v:g}mL 가 나와요 '
                         f'(튜브를 {hi_v + pour_ml:g}mL 이하로 채우세요)')
    if target < lo_v:
        raise ValueError(f'튜브 {have_ml:g}mL 에서 {pour_ml:g}mL 는 못 따라요. '
                         f'{pts[-1][0]:g}° 에서도 {lo_v:g}mL 는 남아요')
    for (a0, v0), (a1, v1) in zip(pts, pts[1:]):
        if v1 <= target <= v0:
            return a0 + (a1 - a0) * (v0 - target) / (v0 - v1) if v0 != v1 else a0
    raise ValueError('표가 각도에 따라 줄어들지 않아요 (pour_table 확인)')
