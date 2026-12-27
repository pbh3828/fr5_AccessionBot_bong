"""funnel_pick 실행 중 카메라 화면 (D435 한 대를 화면과 측정이 같이 쓴다).

OpenCV 창과 카메라는 메인 스레드가 맡고, 로봇 순서는 작업 스레드가 돈다.
작업 스레드가 사진이 필요하면 CamProxy.frames(n) 로 메인 스레드에 부탁한다.
"""
import queue
import threading

import cv2
import numpy as np

from cm_teach_test import rs_marker

GREEN, GRAY, CYAN, BLACK, MAGENTA = (0, 220, 0), (170, 170, 170), (255, 255, 0), (0, 0, 0), (255, 0, 255)
WIN = 'funnel_pick'


def put(img, text, org, scale=0.7, color=CYAN, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


class CamProxy:
    """작업 스레드용 카메라. frames(n) 은 메인 스레드가 찍어서 넘겨준다."""

    def __init__(self, cam):
        self.K, self.dist, self.d2c_mm = cam.K, cam.dist, cam.d2c_mm
        self.requests = queue.Queue()

    def frames(self, n):
        done = threading.Event()
        box = {}
        self.requests.put((n, done, box))
        done.wait()
        return box['frames']


class Viewer:
    def __init__(self, cam, marker_id, size_mm, circle=None):
        self.cam = cam
        self.circle = circle               # 색 동그라미 모드 (cap): {diameter_mm, hsv_lo, hsv_hi, ...}
        self.marker_id = marker_id
        self.size_mm = size_mm
        self.detect = rs_marker.make_detector()
        self.status = 'ready'
        self.lines = []                      # 측정 결과 등 화면에 남길 글 (영문·숫자)
        cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)

    def draw_circle(self, img, status):
        from cm_teach_test import rs_circle
        out = img.copy()
        c = self.circle
        cs = rs_circle.find_circles(img, c['hsv_lo'], c['hsv_hi'], int(c.get('min_px', 25)),
                                    int(c.get('max_px', 400)), float(c.get('min_round', 0.7)))
        for k, (u, v, d, rnd) in enumerate(cs):
            col = GREEN if k == 0 else GRAY
            cv2.circle(out, (int(u), int(v)), int(d / 2), col, 3 if k == 0 else 1, cv2.LINE_AA)
            if k == 0:
                z = self.cam.K[0, 0] * float(c['diameter_mm']) / d
                put(out, f'{d:.0f}px  {z:.0f}mm  round {rnd:.2f}', (int(u - d / 2), int(v - d / 2) - 10), 0.6, GREEN)
        put(out, f'CIRCLE {c["diameter_mm"]}mm: ' + ('OK' if cs else 'NOT FOUND'), (10, 36), 0.9,
            GREEN if cs else (0, 0, 255))
        put(out, status, (10, 68), 0.7)
        for k, ln in enumerate(self.lines):
            put(out, ln, (10, 100 + 28 * k), 0.6)
        cv2.imshow(WIN, out)
        cv2.waitKey(1)

    def draw(self, img, status):
        if self.circle:
            return self.draw_circle(img, status)
        out = img.copy()
        corners, ids, _ = self.detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        found = False
        for c, i in zip(corners if ids is not None else [], ids.flatten() if ids is not None else []):
            p = c.reshape(4, 2)
            if int(i) == self.marker_id:
                found = True
                cv2.polylines(out, [p.astype(int)], True, GREEN, 3, cv2.LINE_AA)
                cv2.circle(out, tuple(p[0].astype(int)), 6, MAGENTA, -1)
                side = float(np.mean([np.linalg.norm(p[k] - p[(k + 1) % 4]) for k in range(4)]))
                r = rs_marker.solve(c, self.cam.K, self.cam.dist, self.size_mm)
                txt = f'ID {i}  {side:.0f}px' + (f'  {np.linalg.norm(r[1]):.0f}mm' if r else '')
                put(out, txt, (int(p[:, 0].min()), int(p[:, 1].min()) - 10), 0.6, GREEN)
            else:
                cv2.polylines(out, [p.astype(int)], True, GRAY, 1, cv2.LINE_AA)
                put(out, str(int(i)), tuple(p[0].astype(int)), 0.5, GRAY, 1)
        head = f'FUNNEL ID {self.marker_id}: ' + ('OK' if found else 'NOT FOUND')
        put(out, head, (10, 36), 0.9, GREEN if found else (0, 0, 255))
        put(out, status, (10, 68), 0.7)
        for k, ln in enumerate(self.lines):
            put(out, ln, (10, 100 + 28 * k), 0.6)
        cv2.imshow(WIN, out)
        cv2.waitKey(1)

    def tick(self, proxy):
        """메인 스레드에서 계속 부른다: 측정 부탁이 있으면 n장 찍어 넘기고, 없으면 한 장 보여 준다."""
        try:
            n, done, box = proxy.requests.get_nowait()
        except queue.Empty:
            self.draw(self.cam.frames(1)[0], self.status)
            return
        frames = []
        for k in range(n):
            f = self.cam.frames(1)[0]
            frames.append(f)
            self.draw(f, f'measuring {k + 1}/{n}')
        box['frames'] = frames
        done.set()

    def close(self):
        cv2.destroyAllWindows()
