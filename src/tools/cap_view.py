#!/usr/bin/env python3
"""D435 화면만 띄워서 초록 뚜껑(색 동그라미)이 잡히는지 본다. 로봇은 안 움직인다. (12-29)

    python3 src/tools/cap_view.py
    python3 src/tools/cap_view.py --res 1280x720 --yaml src/cm_teach_test/config/cap_points.yaml

화면: 잡힌 동그라미(초록 원), 지름 px, 거리 mm(지름 31mm 기준), 둥근 정도.
클릭: 그 점의 HSV 를 터미널에 찍는다 (hsv_lo/hsv_hi 맞출 때).  m: 초록 마스크 보기/끄기.  q: 끝
funnel_pick·aruco_view 와 카메라를 같이 못 쓴다 (먼저 끄기).
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'cm_teach_test'))
from cm_teach_test import rs_circle  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--yaml', default='src/cm_teach_test/config/cap_points.yaml')
    ap.add_argument('--res', default='1280x720')
    a = ap.parse_args()
    c = yaml.safe_load(open(a.yaml))['vision']['circle']
    lo, hi, dmm = c['hsv_lo'], c['hsv_hi'], float(c['diameter_mm'])
    w, h = (int(v) for v in a.res.split('x'))

    from cm_teach_test import cam_client
    url = cam_client.server_url()
    if url:                                    # 12-29 cam_server 가 켜져 있으면 거기서 받음
        rc = cam_client.RemoteD435(url)
        K, w, h = rc.K, int(rc.info['w']), int(rc.info['h'])
        grab, stop = rc.read, (lambda: None)
        print(f'D435: cam_server({url}) 에서 받아요')
    else:
        import pyrealsense2 as rs
        pipe, cfg = rs.pipeline(), rs.config()
        cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, 30)
        prof = pipe.start(cfg)
        intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.0]])

        def grab():
            fr = pipe.wait_for_frames().get_color_frame()
            return np.asanyarray(fr.get_data()).copy() if fr else None
        stop = pipe.stop
    print(f'D435 {w}x{h}  fx {K[0, 0]:.0f}.  클릭 = HSV, m = 마스크, q = 끝')

    state = {'img': None, 'mask': False}

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and state['img'] is not None:
            hsv = cv2.cvtColor(state['img'], cv2.COLOR_BGR2HSV)[y, x]
            print(f'  ({x},{y}) HSV {hsv.tolist()}   (설정 lo {lo} hi {hi})')

    cv2.namedWindow('cap_view', cv2.WINDOW_NORMAL)
    cv2.setMouseCallback('cap_view', on_mouse)
    try:
        while True:
            img = grab()
            if img is None:
                continue
            state['img'] = img
            out = cv2.cvtColor(rs_circle.mask_hsv(img, lo, hi), cv2.COLOR_GRAY2BGR) if state['mask'] else img.copy()
            cs = rs_circle.find_circles(img, lo, hi, int(c.get('min_px', 25)), int(c.get('max_px', 400)),
                                        float(c.get('min_round', 0.7)))
            for k, (u, v, d, rnd) in enumerate(cs):
                col = (0, 255, 0) if k == 0 else (160, 160, 160)
                cv2.circle(out, (int(u), int(v)), int(d / 2), col, 3 if k == 0 else 1, cv2.LINE_AA)
                if k == 0:
                    z = K[0, 0] * dmm / d
                    p = rs_circle.to_opt(u, v, d, K, dmm)
                    cv2.drawMarker(out, (int(u), int(v)), col, cv2.MARKER_CROSS, 20, 2)
                    cv2.putText(out, f'{d:.0f}px  {z:.0f}mm  round {rnd:.2f}  cam x{p[0]:+.0f} y{p[1]:+.0f}',
                                (int(u - d / 2), max(20, int(v - d / 2) - 10)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2, cv2.LINE_AA)
            msg = f'CIRCLE {dmm:g}mm: ' + ('OK' if cs else 'NOT FOUND') + '   click=HSV  m=mask  q=quit'
            cv2.putText(out, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0) if cs else (0, 0, 255), 2,
                        cv2.LINE_AA)
            cv2.drawMarker(out, (w // 2, h // 2), (255, 255, 0), cv2.MARKER_CROSS, 30, 1)
            cv2.imshow('cap_view', out)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('m'):
                state['mask'] = not state['mask']
    finally:
        stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
