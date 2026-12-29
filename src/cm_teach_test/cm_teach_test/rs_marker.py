"""D435로 ArUco 마커를 여러 장 찍어 광학 좌표계 자세를 구한다 (pyrealsense2 + OpenCV)."""
import os
import time

import cv2
import numpy as np

from cm_teach_test import funnel_geom as g


def make_detector(dict_name='DICT_4X4_50'):
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, 'ArucoDetector'):
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(d, p)
        return det.detectMarkers
    p = cv2.aruco.DetectorParameters_create()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=p)


def solve(corners, K, dist, size_mm):
    h = size_mm / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.reshape(4, 2).astype(np.float32), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (rvec.reshape(3), tvec.reshape(3)) if ok else None


def D435(warmup=20):
    """cam_server 가 켜져 있으면(또는 CAM_SERVER) 거기서 받고, 아니면 직접 연다 (12-29)."""
    from cm_teach_test import cam_client
    url = cam_client.server_url()
    if url:
        print(f'  D435: cam_server({url}) 에서 받아요')
        return cam_client.RemoteD435(url)
    return LocalD435(warmup)


class LocalD435:
    """컬러 1280x720 + 깊이(외부값을 얻으려고만 켠다)."""

    def __init__(self, warmup=20):
        import pyrealsense2 as rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
        cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
        prof = self.pipe.start(cfg)
        cs = prof.get_stream(rs.stream.color).as_video_stream_profile()
        ds = prof.get_stream(rs.stream.depth).as_video_stream_profile()
        it = cs.get_intrinsics()
        self.K = np.array([[it.fx, 0, it.ppx], [0, it.fy, it.ppy], [0, 0, 1]], float)
        self.dist = np.array(it.coeffs, float)
        # 깊이 → 컬러 외부값: p_color = R·p_depth + t  (R 은 열 우선 9개).
        # 우리가 필요한 것은 '깊이 좌표계에서 본 컬러 원점' = -Rᵀ·t 이다.
        # (12-15 수정: t 를 그대로 쓰면 컬러 원점이 반대쪽으로 가서 약 30mm 어긋났다)
        ex = ds.get_extrinsics_to(cs)
        R = np.array(ex.rotation, float).reshape(3, 3).T
        t = np.array(ex.translation, float)
        self.d2c_mm = -R.T @ t * 1000.0
        for _ in range(warmup):                             # 자동 노출 안정
            self.pipe.wait_for_frames()

    def frames(self, n):
        out = []
        while len(out) < n:
            f = self.pipe.wait_for_frames().get_color_frame()
            if f:
                out.append(np.asanyarray(f.get_data()).copy())
        return out

    def close(self):
        self.pipe.stop()


def look(cam, marker_id, size_mm, n_frames, detect=None, save_dir=None):
    """-> dict(n_ok, T_opt_marker(중앙값), side_px, image_path)."""
    detect = detect or make_detector()
    Ts, sides, last = [], [], None
    imgs = cam.frames(n_frames)
    for img in imgs:
        corners, ids, _ = detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        if ids is None:
            continue
        for c, i in zip(corners, ids.flatten()):
            if int(i) != marker_id:
                continue
            r = solve(c, cam.K, cam.dist, size_mm)
            if r is None:
                continue
            Ts.append(g.T_from_rvec(*r))
            p = c.reshape(4, 2)
            sides.append(float(np.mean([np.linalg.norm(p[k] - p[(k + 1) % 4]) for k in range(4)])))
            last = (img, c)
    res = dict(n_ok=len(Ts), n_total=len(imgs), T_opt_marker=g.median_pose(Ts) if Ts else None,
               side_px=float(np.median(sides)) if sides else 0.0, image_path=None)
    if save_dir:
        os.makedirs(save_dir, exist_ok=True)
        img = (last[0] if last else imgs[-1]).copy()
        if last:
            cv2.polylines(img, [last[1].reshape(-1, 2).astype(int)], True, (0, 255, 0), 3)
        path = os.path.join(save_dir, time.strftime('look_%Y%m%d_%H%M%S.png'))
        cv2.imwrite(path, img)
        res['image_path'] = path
    return res
