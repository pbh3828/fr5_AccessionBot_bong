#!/usr/bin/env python3
"""ArUco 인식 확인 화면 (ROS 없이).

D435(또는 웹캠) 영상을 띄우고, 찾은 마커마다 테두리 선·ID·크기·거리를 그린다.
초록 굵은 선 = 인식 성공, 빨간 얇은 선 = 마커 후보로 잡았지만 못 읽음, 분홍 점 = 0번 꼭짓점.
글씨: 'ID:한 변 픽셀 거리mm' (~ 는 보정값 없이 대략 계산한 거리)

    python3 src/tools/aruco_view.py                 # D435 (pyrealsense2), 마커 8mm
    python3 src/tools/aruco_view.py --cam 4         # 일반 카메라 /dev/video4
    python3 src/tools/aruco_view.py --size-mm 15    # 다른 크기 마커
    python3 src/tools/aruco_view.py --image a.png   # 사진 파일로 확인

키: q 끝, s 화면 저장(aruco_view_시각.png)
D435를 ROS realsense 노드가 쓰고 있으면 열리지 않는다. 그 노드를 먼저 끈다.
"""
import argparse
import math
import time

import cv2
import numpy as np

DICT_NAME = 'DICT_4X4_50'


# ------------------------------------------------------------ 검출 (OpenCV 4.5 / 4.7+ 둘 다)

def make_detector(dict_name):
    if not hasattr(cv2, 'aruco'):
        raise SystemExit('cv2.aruco가 없어요: pip3 install --user "opencv-contrib-python<4.11"')
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    if hasattr(cv2.aruco, 'ArucoDetector'):                     # 4.7 이상
        det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
        return det.detectMarkers
    params = cv2.aruco.DetectorParameters_create()             # 4.5 (Ubuntu 22.04 기본)
    return lambda gray: cv2.aruco.detectMarkers(gray, d, parameters=params)


def marker_distance(corners, K, dist, size_m):
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, _, tvec = cv2.solvePnP(obj, corners.reshape(4, 2).astype(np.float32), K, dist,
                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return float(np.linalg.norm(tvec)) if ok else None


def draw(frame, detect, K, dist, size_m, approx_K):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, rejected = detect(gray)
    out = frame.copy()
    for c in rejected or []:
        cv2.polylines(out, [c.reshape(-1, 2).astype(int)], True, (0, 0, 255), 1, cv2.LINE_AA)
    n = 0 if ids is None else len(ids)
    sides, dists = [], []
    for c, i in zip(corners if n else [], ids.flatten() if n else []):
        p = c.reshape(4, 2)
        cv2.polylines(out, [p.astype(int)], True, (0, 255, 0), 3, cv2.LINE_AA)   # 바운더리
        cv2.circle(out, tuple(p[0].astype(int)), 5, (255, 0, 255), -1)           # 0번 꼭짓점
        side = float(np.mean([np.linalg.norm(p[k] - p[(k + 1) % 4]) for k in range(4)]))
        d = marker_distance(c, K, dist, size_m)
        # 한 줄: ID, 한 변 픽셀, 거리 (~ = 카메라 보정값 없이 대략 계산)
        txt = f'{i}:{side:.0f}px'
        if d is not None:
            txt += f' {"~" if approx_K else ""}{d * 1000:.0f}mm'
        if n > 6:                      # 여러 장이 붙어 있으면 글씨가 겹쳐서 ID만
            txt = str(i)
            sides.append(side)
            dists.append(d)
        scale = 0.5 if n > 6 else 0.7
        org = (int(p[:, 0].min()), int(p[:, 1].min()) - 6)
        cv2.putText(out, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, txt, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 255, 0), 1, cv2.LINE_AA)
    info = f'found {n}   rejected {len(rejected or [])}   marker {size_m * 1000:.0f}mm'
    if sides:
        ds = [x for x in dists if x is not None]
        info += f'   avg {np.mean(sides):.0f}px' + (f' {"~" if approx_K else ""}{np.mean(ds) * 1000:.0f}mm' if ds else '')
    cv2.putText(out, info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(out, info, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 0), 2, cv2.LINE_AA)
    return out, n


# ------------------------------------------------------------ 영상 소스

class RealSense:
    def __init__(self, w=1280, h=720):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, 30)
        prof = self.pipe.start(cfg)
        it = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.K = np.array([[it.fx, 0, it.ppx], [0, it.fy, it.ppy], [0, 0, 1]], float)
        self.dist = np.array(it.coeffs, float)
        self.approx = False

    def read(self):
        f = self.pipe.wait_for_frames().get_color_frame()
        return None if not f else np.asanyarray(f.get_data())

    def close(self):
        self.pipe.stop()


class Webcam:
    def __init__(self, index, w=1280, h=720):
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if not self.cap.isOpened():
            raise SystemExit(f'카메라 {index}를 열 수 없어요 (v4l2-ctl --list-devices 로 번호 확인)')
        ok, f = self.cap.read()
        if not ok:
            raise SystemExit('영상을 못 읽었어요')
        self.K, self.dist, self.approx = approx_intrinsics(f.shape[1], f.shape[0]), np.zeros(5), True

    def read(self):
        ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        self.cap.release()


def approx_intrinsics(w, h, hfov_deg=69.0):
    """보정값이 없을 때: D435 컬러 화각(약 69°)으로 대략 계산. 거리는 '(대략)'으로 표시."""
    fx = w / 2 / math.tan(math.radians(hfov_deg / 2))
    return np.array([[fx, 0, w / 2], [0, fx, h / 2], [0, 0, 1]], float)


# ------------------------------------------------------------ main

def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--size-mm', type=float, default=8.0, help='검은 부분 한 변 (기본 8mm)')
    ap.add_argument('--cam', type=int, help='일반 카메라 번호 (/dev/videoN). 없으면 D435')
    ap.add_argument('--image', help='사진 파일로 확인')
    args = ap.parse_args(argv)
    detect = make_detector(DICT_NAME)
    size_m = args.size_mm / 1000.0

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 못 읽었어요: {args.image}')
        out, n = draw(img, detect, approx_intrinsics(img.shape[1], img.shape[0]), np.zeros(5),
                      size_m, True)
        path = args.image.rsplit('.', 1)[0] + '_aruco.png'
        cv2.imwrite(path, out)
        print(f'인식 {n}개, 결과 그림: {path}')
        return

    if args.cam is not None:
        src = Webcam(args.cam)
    else:
        try:
            src = RealSense()
        except ImportError:
            raise SystemExit('pyrealsense2가 없어요. pip3 install --user pyrealsense2 '
                             '또는 --cam 번호로 일반 카메라 모드를 쓰세요')
        except RuntimeError as e:
            raise SystemExit(f'D435를 열 수 없어요: {e}\n(ROS realsense 노드가 켜져 있으면 끄세요)')

    print('q: 끝, s: 화면 저장')
    cv2.namedWindow('aruco_view', cv2.WINDOW_NORMAL)
    t0, frames = time.time(), 0
    try:
        while True:
            f = src.read()
            if f is None:
                continue
            out, _ = draw(f, detect, src.K, src.dist, size_m, src.approx)
            frames += 1
            fps = frames / max(1e-6, time.time() - t0)
            cv2.putText(out, f'{fps:.0f} fps', (10, out.shape[0] - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2, cv2.LINE_AA)
            cv2.imshow('aruco_view', out)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                path = time.strftime('aruco_view_%H%M%S.png')
                cv2.imwrite(path, out)
                print('저장:', path)
    finally:
        src.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
