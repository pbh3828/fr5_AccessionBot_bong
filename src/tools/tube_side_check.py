#!/usr/bin/env python3
"""옆에서 본 튜브 검은 띠 확인 화면 (ROS 없이).

D435 영상에서 튜브 둘레 검은 띠를 찾아 양 끝과 중심을 그린다.
  초록 = 고른 튜브 (화면 가운데에 가장 가까운 것): 양 끝 세로선, 중심선
  노랑 = 다른 튜브
  위: 양 끝 px, 폭 px, 카메라 기준 위치 x(좌우), y(위아래), 거리(mm)
  아래: 최근 30프레임 인식률과 흔들림

    python3 src/tools/tube_side_check.py                 # 튜브 지름 30mm, 검정 기준 100
    python3 src/tools/tube_side_check.py --tube-mm 29.5  # 자로 잰 튜브 바깥지름
    python3 src/tools/tube_side_check.py --thresh 120    # 띠가 끊기면 올리기
    python3 src/tools/tube_side_check.py --image a.png   # 사진으로 확인

키: q 끝, s 화면 저장, m 마스크 보기, r 통계 초기화
창 위 thresh 막대로 검정 기준을 실시간으로 바꿀 수 있다.
마우스로 끌면 그 네모 안에서만 찾는다 (보라색). 오른쪽 클릭 = 해제.
"""
import argparse
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from aruco_view import RealSense, Webcam, approx_intrinsics  # noqa: E402
from band_detect import find_bands, to_camera_mm  # noqa: E402
from tube_check import GREEN, YELLOW, RED, Stats, put  # noqa: E402


ROI = {'box': None, 'start': None, 'drag': None}


def on_mouse(ev, x, y, flags, _):
    """마우스로 끌어서 찾을 영역 지정. 오른쪽 클릭 = 영역 해제."""
    if ev == cv2.EVENT_LBUTTONDOWN:
        ROI['start'], ROI['drag'] = (x, y), (x, y)
    elif ev == cv2.EVENT_MOUSEMOVE and ROI['start']:
        ROI['drag'] = (x, y)
    elif ev == cv2.EVENT_LBUTTONUP and ROI['start']:
        (x0, y0), (x1, y1) = ROI['start'], (x, y)
        if abs(x1 - x0) > 10 and abs(y1 - y0) > 10:
            ROI['box'] = (min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1))
        ROI['start'] = ROI['drag'] = None
    elif ev == cv2.EVENT_RBUTTONDOWN:
        ROI['box'] = None


def process(frame, K, args, st, show_mask):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if ROI['box']:                       # 영역 밖은 밝게 칠해서 안 찾음
        x0, y0, x1, y1 = ROI['box']
        g2 = gray.copy()
        g2[:] = 255
        g2[y0:y1, x0:x1] = gray[y0:y1, x0:x1]
        gray = g2
    cands, mask = find_bands(gray, K[0, 0], args.tube_mm, args.zmin, args.zmax, args.thresh,
                             cx_img=K[0, 2])
    out = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR) if show_mask else frame.copy()
    h, w = out.shape[:2]
    for d in cands[1:]:
        x, y, bw, bh = d['rect']
        cv2.rectangle(out, (x, y), (x + bw, y + bh), YELLOW, 1)
    if cands:
        d = cands[0]
        p = to_camera_mm(d['center'], d['row_y'], d['width'], K, args.tube_mm)
        st.add(True, (d['center'], d['row_y']), p[2])
        y0, y1 = max(0, d['top'] - 40), min(h - 1, d['bottom'] + 40)
        for u in (d['left'], d['right']):
            cv2.line(out, (int(round(u)), y0), (int(round(u)), y1), GREEN, 2, cv2.LINE_AA)
        cu = int(round(d['center']))
        cv2.line(out, (cu, 0), (cu, h - 1), GREEN, 1, cv2.LINE_AA)
        cv2.drawMarker(out, (cu, int(d['row_y'])), GREEN, cv2.MARKER_CROSS, 24, 2)
        put(out, f'TUBE: OK   tubes {len(cands)}', (10, 36), 0.9, GREEN)
        put(out, f'left {d["left"]:.0f}  right {d["right"]:.0f}  center {d["center"]:.1f}px  '
                 f'width {d["width"]:.1f}px  tilt {d["slope"]:+.2f}', (10, 66))
        put(out, f'cam x {p[0]:+.1f}  y {p[1]:+.1f}  dist {p[2]:.0f}mm  '
                 f'(off center {d["center"] - K[0, 2]:+.0f}px, tube {args.tube_mm:g}mm)', (10, 92))
    else:
        st.add(False)
        put(out, 'TUBE: NOT FOUND', (10, 36), 0.9, RED)
        put(out, 'press m to see dark mask, try --thresh', (10, 66))
    cv2.line(out, (int(K[0, 2]), 0), (int(K[0, 2]), h - 1), (200, 200, 200), 1)   # 화면 중심선
    if ROI['box']:
        cv2.rectangle(out, ROI['box'][:2], ROI['box'][2:], (255, 0, 255), 2)
    if ROI['start'] and ROI['drag']:
        cv2.rectangle(out, ROI['start'], ROI['drag'], (255, 0, 255), 1)
    rate, txt = st.text()
    put(out, txt, (10, h - 40), 0.6, GREEN if rate >= 95 else RED)
    put(out, ('mask view' if show_mask else 'q quit  s save  m mask  r reset') + f'   thresh {args.thresh}',
        (10, h - 14), 0.5)
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--tube-mm', type=float, default=30.0, help='튜브(검은 띠) 바깥지름 mm')
    ap.add_argument('--thresh', type=int, default=100, help='검정 판정 밝기 0~255')
    ap.add_argument('--zmin', type=float, default=80.0, help='찾을 거리 최소 mm')
    ap.add_argument('--zmax', type=float, default=350.0, help='찾을 거리 최대 mm')
    ap.add_argument('--cam', type=int, help='일반 카메라 번호. 없으면 D435')
    ap.add_argument('--image', help='사진 파일로 확인')
    args = ap.parse_args(argv)
    st = Stats()

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 못 읽었어요: {args.image}')
        K = approx_intrinsics(img.shape[1], img.shape[0])
        out = process(img, K, args, st, False)
        path = args.image.rsplit('.', 1)[0] + '_side.png'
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
            raise SystemExit(f'D435를 열 수 없어요: {e}\n(tube_check·funnel_pick 등 다른 카메라 프로그램을 끄세요)')

    print('q: 끝, s: 화면 저장, m: 마스크 보기, r: 통계 초기화')
    cv2.namedWindow('tube_side_check', cv2.WINDOW_NORMAL)
    cv2.createTrackbar('thresh', 'tube_side_check', args.thresh, 255, lambda v: None)
    cv2.setMouseCallback('tube_side_check', on_mouse)
    print('마우스로 끌어서 찾을 영역 지정, 오른쪽 클릭으로 해제')
    show_mask = False
    try:
        while True:
            f = src.read()
            if f is None:
                continue
            t = cv2.getTrackbarPos('thresh', 'tube_side_check')
            if t != args.thresh:
                args.thresh = t
                st.reset()
            view = process(f, src.K, args, st, show_mask)
            cv2.imshow('tube_side_check', view)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('s'):
                path = time.strftime('tube_side_%H%M%S.png')
                cv2.imwrite(path, view)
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
