#!/usr/bin/env python3
"""깔때기 마커(ID 2) 확인 화면 (ROS 없이).

카메라 영상 위에 깔때기 마커만 따로 추적해서 보여 준다.
  - 상태: OK(초록) / NOT FOUND(빨강)
  - 카메라 기준 위치 x, y, z(mm)와 거리
  - 마커 회전 각도(화면 기준, 0° = 마커 윗변이 수평) → 막대 방향 확인용
  - 최근 30프레임 인식률과 흔들림(중심 px, 거리 mm 표준편차)
다른 ID 마커는 회색 선으로만 표시한다.

    python3 src/tools/funnel_check.py              # D435, ID 2, 마커 8mm
    python3 src/tools/funnel_check.py --cam 4      # 일반 카메라 모드
    python3 src/tools/funnel_check.py --id 1 --size-mm 8
    python3 src/tools/funnel_check.py --image a.png

키: q 끝, s 화면 저장, r 통계 초기화
"""
import argparse
import math
import os
import sys
import time
from collections import deque

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from aruco_view import DICT_NAME, RealSense, Webcam, approx_intrinsics, make_detector  # noqa: E402

GREEN, RED, GRAY, CYAN, BLACK = (0, 220, 0), (0, 0, 255), (160, 160, 160), (255, 255, 0), (0, 0, 0)
HIST = 30


def put(img, text, org, scale=0.7, color=CYAN, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def pose(corners, K, dist, size_m):
    """-> (tvec mm (3,), rvec) 또는 None."""
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.reshape(4, 2).astype(np.float32), K, dist,
                                  flags=cv2.SOLVEPNP_IPPE_SQUARE)
    return (tvec.reshape(3) * 1000.0, rvec) if ok else None


class Tracker:
    def __init__(self):
        self.reset()

    def reset(self):
        self.seen = deque(maxlen=HIST)
        self.centers = deque(maxlen=HIST)
        self.dists = deque(maxlen=HIST)

    def add(self, found, center=None, dist_mm=None):
        self.seen.append(found)
        if found:
            self.centers.append(center)
            if dist_mm is not None:
                self.dists.append(dist_mm)

    def rate(self):
        return 100.0 * sum(self.seen) / len(self.seen) if self.seen else 0.0

    def jitter(self):
        c = np.std(np.array(self.centers), axis=0).max() if len(self.centers) > 2 else float('nan')
        d = np.std(self.dists) if len(self.dists) > 2 else float('nan')
        return c, d


def process(frame, detect, K, dist, size_m, target, approx, trk):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detect(gray)
    out = frame.copy()
    hit = None
    if ids is not None:
        for c, i in zip(corners, ids.flatten()):
            p = c.reshape(4, 2)
            if int(i) == target and hit is None:
                hit = p
            else:
                cv2.polylines(out, [p.astype(int)], True, GRAY, 1, cv2.LINE_AA)
                put(out, str(int(i)), tuple(p[0].astype(int)), 0.45, GRAY, 1)

    pad = 10
    if hit is None:
        trk.add(False)
        put(out, f'FUNNEL ID {target}: NOT FOUND', (pad, 40), 1.0, RED, 2)
    else:
        center = hit.mean(axis=0)
        side = float(np.mean([np.linalg.norm(hit[k] - hit[(k + 1) % 4]) for k in range(4)]))
        ang = math.degrees(math.atan2(hit[1][1] - hit[0][1], hit[1][0] - hit[0][0]))
        pz = pose(hit, K, dist, size_m)
        t = pz[0] if pz else None
        d = float(np.linalg.norm(t)) if t is not None else None
        trk.add(True, center, d)

        cv2.polylines(out, [hit.astype(int)], True, GREEN, 3, cv2.LINE_AA)
        cv2.circle(out, tuple(hit[0].astype(int)), 6, (255, 0, 255), -1)
        cv2.drawMarker(out, tuple(center.astype(int)), GREEN, cv2.MARKER_CROSS, 20, 2)
        # 마커 윗변 방향 화살표 (막대 방향 확인)
        a = math.radians(ang)
        tip = (int(center[0] + 1.2 * side * math.cos(a)), int(center[1] + 1.2 * side * math.sin(a)))
        cv2.arrowedLine(out, tuple(center.astype(int)), tip, (0, 200, 255), 2, cv2.LINE_AA, tipLength=0.25)
        if pz is not None and not approx:
            cv2.drawFrameAxes(out, K, dist, pz[1], (t / 1000.0).reshape(3, 1), size_m * 1.5, 2)

        put(out, f'FUNNEL ID {target}: OK', (pad, 40), 1.0, GREEN, 2)
        y = 75
        s = '~' if approx else ''
        lines = [f'side {side:.0f}px   center ({center[0]:.0f}, {center[1]:.0f})px   angle {ang:+.1f} deg']
        if t is not None:
            lines.append(f'cam xyz {s}({t[0]:+.0f}, {t[1]:+.0f}, {t[2]:.0f})mm   dist {s}{d:.0f}mm')
        if side < 30:
            lines.append('! too small (<30px): move camera closer')
        for ln in lines:
            put(out, ln, (pad, y), 0.6, RED if ln.startswith('!') else CYAN, 2)
            y += 28

    cj, dj = trk.jitter()
    fmt = lambda v, u: '-' if math.isnan(v) else f'{v:.1f}{u}'  # noqa: E731
    stat = f'detect {trk.rate():.0f}% (last {len(trk.seen)})   jitter center {fmt(cj, "px")}  dist {fmt(dj, "mm")}'
    put(out, stat, (pad, out.shape[0] - 40), 0.6, GREEN if trk.rate() >= 95 else RED, 2)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--id', type=int, default=2, help='깔때기 마커 ID (기본 2)')
    ap.add_argument('--size-mm', type=float, default=8.0, help='검은 부분 한 변 (기본 8mm)')
    ap.add_argument('--cam', type=int, help='일반 카메라 번호 (/dev/videoN). 없으면 D435')
    ap.add_argument('--image', help='사진 파일로 확인')
    args = ap.parse_args(argv)
    detect = make_detector(DICT_NAME)
    size_m = args.size_mm / 1000.0
    trk = Tracker()

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 못 읽었어요: {args.image}')
        out = process(img, detect, approx_intrinsics(img.shape[1], img.shape[0]), np.zeros(5),
                      size_m, args.id, True, trk)
        path = args.image.rsplit('.', 1)[0] + '_funnel.png'
        cv2.imwrite(path, out)
        print(f'ID {args.id} {"찾음" if trk.rate() else "못 찾음"}, 결과 그림: {path}')
        return

    if args.cam is not None:
        src = Webcam(args.cam)
    else:
        try:
            src = RealSense()
        except ImportError:
            raise SystemExit('pyrealsense2가 없어요. pip3 install --user pyrealsense2 또는 --cam 번호')
        except RuntimeError as e:
            raise SystemExit(f'D435를 열 수 없어요: {e}\n(ROS realsense 노드나 aruco_view가 켜져 있으면 끄세요)')

    print('q: 끝, s: 화면 저장, r: 통계 초기화')
    cv2.namedWindow('funnel_check', cv2.WINDOW_NORMAL)
    t0, frames = time.time(), 0
    try:
        while True:
            f = src.read()
            if f is None:
                continue
            out = process(f, detect, src.K, src.dist, size_m, args.id, src.approx, trk)
            frames += 1
            put(out, f'{frames / max(1e-6, time.time() - t0):.0f} fps', (10, out.shape[0] - 12), 0.5)
            cv2.imshow('funnel_check', out)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                path = time.strftime('funnel_check_%H%M%S.png')
                cv2.imwrite(path, out)
                print('저장:', path)
            if k == ord('r'):
                trk.reset()
    finally:
        src.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
