"""랙 ArUco (P05 5.2). 순수 함수."""
import math

import cv2
import numpy as np


def detect(img_bgr, K, dist, size_m, dict_name='DICT_4X4_50'):
    """-> {id: 4x4 카메라 기준 마커 자세}."""
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    corners, ids, _ = detector.detectMarkers(img_bgr)
    out = {}
    if ids is None:
        return out
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
    for c, i in zip(corners, ids.flatten()):
        ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2), K, dist,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(rvec)[0]
        T[:3, 3] = tvec.reshape(3)
        out[int(i)] = T
    return out


def rack_pose(p1, p2, offset, z):
    """두 마커 위치(world, m) -> 랙 자세 4x4. 원점 = p1 + offset(랙 축 기준), yaw = atan2(p2 - p1)."""
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    yaw = math.atan2(p2[1] - p1[1], p2[0] - p1[0])
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p1 + R @ np.asarray(offset, float)
    T[2, 3] = z
    return T


def slot_points(rack_T, slots, pitch_x, pitch_y, top_z_rel=0.0):
    """slots: {이름: (열, 행)} -> {이름: world 위치 (3,)}."""
    out = {}
    for name, (col, row) in slots.items():
        p = np.array([col * pitch_x, row * pitch_y, top_z_rel, 1.0])
        out[name] = (rack_T @ p)[:3]
    return out


def project(points_world, T_cam_world, K):
    """world 점 (N,3) -> 픽셀 (N,2). T_cam_world: world -> 카메라 광학 프레임."""
    P = np.c_[np.asarray(points_world, float), np.ones(len(points_world))]
    pc = (T_cam_world @ P.T)[:3]
    uv = K @ pc
    return (uv[:2] / uv[2]).T


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])
