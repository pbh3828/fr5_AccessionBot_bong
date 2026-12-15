#!/usr/bin/env python3
"""튜브 입구 검은 고리 확인 화면 (ROS 없이).

D435 영상에서 튜브 입구의 검은 띠를 찾아 원·중심·위치를 그린다.
  초록 = 고른 튜브 (굵은 원, 중심 십자), 노랑 얇은 원 = 다른 후보
  위: 카메라 기준 위치 x, y, 거리(mm)  ← 원 크기와 실제 지름으로 계산
  아래: 최근 30프레임 인식률과 흔들림

    python3 src/tools/tube_check.py                  # D435, 고리 바깥 지름 30mm
    python3 src/tools/tube_check.py --ring-mm 31     # 실제 띠 바깥 지름에 맞추기
    python3 src/tools/tube_check.py --thresh 120     # 검정 판정 밝기 (기본 100, 0 이면 자동)
    python3 src/tools/tube_check.py --cam 4          # 일반 카메라 모드
    python3 src/tools/tube_check.py --image a.png    # 사진으로 확인

키: q 끝, s 화면 저장, m 마스크(검게 판정된 곳) 보기 전환, r 통계 초기화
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
from aruco_view import RealSense, Webcam, approx_intrinsics  # noqa: E402
from ring_detect import find_rings, to_camera_mm  # noqa: E402

GREEN, YELLOW, RED, CYAN, BLACK = (0, 220, 0), (0, 220, 255), (0, 0, 255), (255, 255, 0), (0, 0, 0)
HIST = 30


def put(img, text, org, scale=0.6, color=CYAN, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


class Stats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.seen, self.c, self.z = deque(maxlen=HIST), deque(maxlen=HIST), deque(maxlen=HIST)

    def add(self, hit, center=None, z=None):
        self.seen.append(hit)
        if hit:
            self.c.append(center)
            self.z.append(z)

    def text(self):
        rate = 100.0 * sum(self.seen) / len(self.seen) if self.seen else 0.0
        cj = np.std(np.array(self.c), axis=0).max() if len(self.c) > 2 else float('nan')
        zj = np.std(self.z) if len(self.z) > 2 else float('nan')
        f = lambda v, u: '-' if math.isnan(v) else f'{v:.1f}{u}'  # noqa: E731
        return rate, f'detect {rate:.0f}% (last {len(self.seen)})   jitter center {f(cj, "px")}  dist {f(zj, "mm")}'


def process(frame, K, args, st, show_mask):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    cands, mask = find_rings(gray, K[0, 0], args.ring_mm, args.zmin, args.zmax, args.thresh)
    out = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) if show_mask else frame.copy()
    for d in cands[1:]:
        cv2.ellipse(out, (d['center'], d['axes'], d['angle']), YELLOW, 1, cv2.LINE_AA)
    if cands:
        d = cands[0]
        p = to_camera_mm(d['center'], d['r'], K, args.ring_mm)
        st.add(True, d['center'], p[2])
        c = tuple(int(v) for v in d['center'])
        cv2.ellipse(out, (d['center'], d['axes'], d['angle']), GREEN, 3, cv2.LINE_AA)
        if d['is_ring']:
            cv2.circle(out, c, int(d['r_in']), GREEN, 1, cv2.LINE_AA)
        cv2.drawMarker(out, c, GREEN, cv2.MARKER_CROSS, 24, 2)
        put(out, 'TUBE: OK' + ('  (ring)' if d['is_ring'] else '  (disk)'), (10, 36), 0.9, GREEN)
        put(out, f'center ({d["center"][0]:.0f}, {d["center"][1]:.0f})px   r {d["r"]:.0f}px   '
                 f'round {d["roundness"]:.2f}   candidates {len(cands)}', (10, 66))
        put(out, f'cam xyz ({p[0]:+.0f}, {p[1]:+.0f}, {p[2]:.0f})mm  (ring {args.ring_mm:.0f}mm)',
            (10, 92))
    else:
        st.add(False)
        put(out, 'TUBE: NOT FOUND', (10, 36), 0.9, RED)
        put(out, 'press m to see dark mask, try --thresh', (10, 66))
    h, w = out.shape[:2]
    cv2.drawMarker(out, (w // 2, h // 2), (200, 200, 200), cv2.MARKER_CROSS, 16, 1)   # 화면 중심
    rate, txt = st.text()
    put(out, txt, (10, h - 40), 0.6, GREEN if rate >= 95 else RED)
    put(out, 'mask view' if show_mask else 'q quit  s save  m mask  r reset', (10, h - 14), 0.5)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--ring-mm', type=float, default=30.0, help='검은 띠 바깥 지름 (mm)')
    ap.add_argument('--thresh', type=int, default=100, help='검정 판정 밝기 0~255 (0 이면 자동)')
    ap.add_argument('--zmin', type=float, default=100.0, help='찾을 거리 최소 (mm)')
    ap.add_argument('--zmax', type=float, default=450.0, help='찾을 거리 최대 (mm)')
    ap.add_argument('--cam', type=int, help='일반 카메라 번호. 없으면 D435')
    ap.add_argument('--image', help='사진 파일로 확인')
    args = ap.parse_args(argv)
    if args.thresh == 0:
        args.thresh = None
    st = Stats()

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 못 읽었어요: {args.image}')
        K = approx_intrinsics(img.shape[1], img.shape[0])
        out = process(img, K, args, st, False)
        path = args.image.rsplit('.', 1)[0] + '_tube.png'
        cv2.imwrite(path, out)
        print(f'{"찾음" if st.seen and st.seen[-1] else "못 찾음"}, 결과 그림: {path}')
        return

    if args.cam is not None:
        src = Webcam(args.cam)
    else:
        try:
            src = RealSense()
        except ImportError:
            raise SystemExit('pyrealsense2가 없어요. pip3 install --user pyrealsense2 또는 --cam 번호')
        except RuntimeError as e:
            raise SystemExit(f'D435를 열 수 없어요: {e}\n(funnel_pick·funnel_check·realsense 노드를 끄세요)')

    print('q: 끝, s: 화면 저장, m: 마스크 보기, r: 통계 초기화')
    cv2.namedWindow('tube_check', cv2.WINDOW_NORMAL)
    show_mask = False
    try:
        while True:
            f = src.read()
            if f is None:
                continue
            cv2.imshow('tube_check', process(f, src.K, args, st, show_mask))
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                path = time.strftime('tube_check_%H%M%S.png')
                cv2.imwrite(path, process(f, src.K, args, st, show_mask))
                print('저장:', path)
            if k == ord('m'):
                show_mask = not show_mask
            if k == ord('r'):
                st.reset()
    finally:
        src.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
