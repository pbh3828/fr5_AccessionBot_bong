#!/usr/bin/env python3
"""cam_server - D435 와 C922 를 이 프로그램 하나만 열고, 영상을 HTTP 로 나눠 준다 (12-29).

대시보드는 실시간 영상을 보고, funnel_pick·color_measure 는 같은 영상을 받아 쓴다
(카메라를 둘이 동시에 못 여는 문제를 없앤다). ROS 없이 돈다.

    python3 src/tools/cam_server.py                 # 기본: C922 6번 1920x1080 노출은 blank.json 값
    python3 src/tools/cam_server.py --c922 6 --exposure 96 --port 8765
    python3 src/tools/cam_server.py --no-d435        # 하나만

다른 프로그램이 이 서버를 쓰게 하려면 환경 변수 CAM_SERVER 를 준다 (run_dashboard.sh 가 해 준다):
    export CAM_SERVER=http://127.0.0.1:8765

주소:
  /info                    카메라 정보 JSON (D435 K·dist·d2c_mm, C922 노출 등)
  /d435.mjpg  /c922.mjpg   실시간 영상 (브라우저용, 줄인 크기)
  /d435.jpg   /c922.jpg    지금 한 장
  /d435/raw?after=N        N 번보다 새 프레임 한 장 (원본 BGR, 헤더 X-Seq X-W X-H) - 프로그램용
  /c922/raw?after=N
  /c922/exposure?v=96      C922 노출 바꾸기
"""
import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np


class Latest:
    """가장 최근 프레임 하나 + 번호. 새 프레임을 기다릴 수 있다."""

    def __init__(self):
        self.cv = threading.Condition()
        self.img = None
        self.seq = 0
        self.t = 0.0
        self.err = ''

    def put(self, img):
        with self.cv:
            self.img = img
            self.seq += 1
            self.t = time.time()
            self.cv.notify_all()

    def wait_newer(self, after, timeout=3.0):
        with self.cv:
            end = time.time() + timeout
            while self.img is None or self.seq <= after:
                left = end - time.time()
                if left <= 0:
                    return None, self.seq
                self.cv.wait(left)
            return self.img, self.seq


class D435Thread(threading.Thread):
    def __init__(self, out):
        super().__init__(daemon=True)
        self.out = out
        self.info = {}

    def run(self):
        while True:
            try:
                import pyrealsense2 as rs
                pipe = rs.pipeline()
                cfg = rs.config()
                cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
                cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
                prof = pipe.start(cfg)
                cs = prof.get_stream(rs.stream.color).as_video_stream_profile()
                ds = prof.get_stream(rs.stream.depth).as_video_stream_profile()
                it = cs.get_intrinsics()
                ex = ds.get_extrinsics_to(cs)
                R = np.array(ex.rotation, float).reshape(3, 3).T
                t = np.array(ex.translation, float)
                self.info = dict(w=it.width, h=it.height,
                                 K=[[it.fx, 0, it.ppx], [0, it.fy, it.ppy], [0, 0, 1]],
                                 dist=list(it.coeffs), d2c_mm=(-R.T @ t * 1000.0).tolist())
                self.out.err = ''
                print(f'D435 열림 {it.width}x{it.height}', flush=True)
                while True:
                    f = pipe.wait_for_frames(5000).get_color_frame()
                    if f:
                        self.out.put(np.asanyarray(f.get_data()).copy())
            except Exception as e:  # noqa: BLE001 끊기면 다시 연다
                self.out.err = str(e)
                print(f'D435: {e} → 3초 뒤 다시', flush=True)
                try:
                    pipe.stop()
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(3)


class C922Thread(threading.Thread):
    def __init__(self, out, index, w, h, exposure):
        super().__init__(daemon=True)
        self.out, self.index, self.w, self.h = out, index, w, h
        self.exposure = float(exposure)
        self.want_exposure = None
        self.info = dict(cam=index, w=w, h=h, exposure=self.exposure)

    def set_exposure(self, v):
        self.want_exposure = max(3.0, min(2047.0, float(v)))

    def run(self):
        while True:
            cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
            if not cap.isOpened():
                self.out.err = f'C922 {self.index} 번을 못 열어요'
                print(self.out.err + ' → 3초 뒤 다시', flush=True)
                time.sleep(3)
                continue
            # color_measure.Cam 과 같은 설정 (자동 노출·화이트밸런스·초점 끄기)
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
            cap.set(cv2.CAP_PROP_AUTO_WB, 0)
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, 5000)
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)
            self.out.err = ''
            print(f'C922 {self.index} 번 열림 {self.w}x{self.h} 노출 {self.exposure:g}', flush=True)
            bad = 0
            while bad < 30:
                if self.want_exposure is not None:
                    self.exposure = self.want_exposure
                    self.want_exposure = None
                    cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)
                    self.info['exposure'] = self.exposure
                ok, f = cap.read()
                if ok:
                    bad = 0
                    self.out.put(f)
                else:
                    bad += 1
                    time.sleep(0.05)
            cap.release()
            self.out.err = 'C922 영상이 끊겼어요'
            time.sleep(1)


def draw_box(img, boxfile):
    try:
        b = json.load(open(boxfile))
        cx, cy, half = int(b['cx']), int(b['cy']), int(b['half'])
        cv2.rectangle(img, (cx - half, cy - half), (cx + half, cy + half), (0, 255, 0), 3)
    except Exception:  # noqa: BLE001
        pass
    return img


def make_handler(cams, boxfile, view_w):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

        def _view(self, name, img):
            img = img.copy()
            if name == 'c922':
                draw_box(img, boxfile)
            h, w = img.shape[:2]
            if w > view_w:
                img = cv2.resize(img, (view_w, int(h * view_w / w)), interpolation=cv2.INTER_AREA)
            return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

        def do_GET(self):  # noqa: N802
            u = urlparse(self.path)
            q = parse_qs(u.query)
            p = u.path.strip('/')
            try:
                if p == 'info':
                    body = {k: dict(ok=c['latest'].img is not None and time.time() - c['latest'].t < 2,
                                    err=c['latest'].err, seq=c['latest'].seq, **c['thread'].info)
                            for k, c in cams.items()}
                    return self._send(200, json.dumps(body).encode(), 'application/json')
                name = p.split('.')[0].split('/')[0]
                if name not in cams:
                    return self._send(404, b'no camera', 'text/plain')
                lat = cams[name]['latest']
                if p.endswith('/raw'):
                    img, seq = lat.wait_newer(int(q.get('after', ['0'])[0]), timeout=5.0)
                    if img is None:
                        return self._send(503, f'no frame ({lat.err})'.encode(), 'text/plain')
                    body = np.ascontiguousarray(img).tobytes()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/octet-stream')
                    self.send_header('Content-Length', str(len(body)))
                    self.send_header('X-Seq', str(seq))
                    self.send_header('X-W', str(img.shape[1]))
                    self.send_header('X-H', str(img.shape[0]))
                    self.end_headers()
                    return self.wfile.write(body)
                if p.endswith('/exposure') and name == 'c922':
                    cams[name]['thread'].set_exposure(float(q['v'][0]))
                    return self._send(200, b'ok', 'text/plain')
                if p.endswith('.jpg'):
                    img, _ = lat.wait_newer(0, timeout=3.0)
                    if img is None:
                        return self._send(503, b'no frame', 'text/plain')
                    return self._send(200, self._view(name, img), 'image/jpeg')
                if p.endswith('.mjpg'):
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    seq = 0
                    while True:
                        img, seq2 = lat.wait_newer(seq, timeout=5.0)
                        if img is None:
                            continue
                        seq = seq2
                        jpg = self._view(name, img)
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                                         str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                        time.sleep(0.08)               # 화면용은 약 10장/초
                return self._send(404, b'?', 'text/plain')
            except (BrokenPipeError, ConnectionResetError):
                return None
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--c922', type=int, default=None, help='C922 번호 (기본: blank.json 의 cam, 없으면 6)')
    ap.add_argument('--res', default=None, help='C922 해상도 (기본: blank.json 의 res, 없으면 1920x1080)')
    ap.add_argument('--exposure', type=float, default=None, help='C922 노출 (기본: blank.json, 없으면 96)')
    ap.add_argument('--blankfile', default='data/color/blank.json')
    ap.add_argument('--boxfile', default='data/color/box.json')
    ap.add_argument('--no-d435', action='store_true')
    ap.add_argument('--no-c922', action='store_true')
    ap.add_argument('--view-width', type=int, default=960, help='화면용 영상 폭')
    a = ap.parse_args()
    try:
        bl = json.load(open(a.blankfile))
    except Exception:  # noqa: BLE001
        bl = {}
    cams = {}
    if not a.no_d435:
        lat = Latest()
        th = D435Thread(lat)
        th.start()
        cams['d435'] = dict(latest=lat, thread=th)
    if not a.no_c922:
        idx = a.c922 if a.c922 is not None else int(bl.get('cam', 6) or 6)
        w, h = (int(v) for v in str(a.res or bl.get('res') or '1920x1080').lower().split('x'))
        expo = a.exposure if a.exposure is not None else float(bl.get('exposure', 96) or 96)
        lat = Latest()
        th = C922Thread(lat, idx, w, h, expo)
        th.start()
        cams['c922'] = dict(latest=lat, thread=th)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(cams, a.boxfile, a.view_width))
    srv.daemon_threads = True
    print(f'cam_server http://{a.host}:{a.port}  (카메라: {", ".join(cams)})', flush=True)
    print(f'다른 프로그램이 쓰게 하려면: export CAM_SERVER=http://{a.host}:{a.port}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    os.environ.setdefault('PYTHONUNBUFFERED', '1')
    main()
