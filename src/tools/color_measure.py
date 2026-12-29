#!/usr/bin/env python3
"""색 측정 화면 (C922 + 뒤에서 비추는 흰 화면, ROS 없이).

튜브 가운데의 네모(ROI) 안 색을 재서, 물만 있을 때(기준) 대비 흡광도를 보여 준다.
    흡광도 A = log10(기준 밝기 / 지금 밝기)   (R, G, B 각각)
  - 물이면 0, 색이 진할수록 커진다. 빨강 색소는 G·B 가, 파랑은 R 이, 노랑은 B 가 주로 커진다.

    python3 src/tools/color_measure.py                 # 카메라 0번
    python3 src/tools/color_measure.py --cam 2         # 다른 번호 (v4l2-ctl --list-devices)
    python3 src/tools/color_measure.py --exposure 150  # 노출 직접 (자동 노출·화이트밸런스는 끔)
    python3 src/tools/color_measure.py --res 1920x1080 --box 30   # 멀리(30cm)서 볼 때
    python3 src/tools/color_measure.py --image a.png   # 사진으로 확인
    python3 src/tools/color_measure.py --once-blank    # 창 없이: 지금 튜브를 기준(물)으로 저장하고 끝 (로봇용)
    python3 src/tools/color_measure.py --once B4       # 창 없이: 한 번 재서 CSV 저장, 'RESULT {json}' 출력하고 끝
      (--once 는 저장된 기준 data/color/blank.json 의 카메라 번호·해상도·노출을 그대로 쓴다.
       화면 창(color_measure)이 켜져 있으면 카메라를 못 열어요 → 끄고 실행)

키:
  더블클릭    네모를 그 자리로 옮기기 (그냥 클릭은 창 선택만)
  b           지금 값을 기준(물)으로 저장
  s           지금 값을 CSV 에 저장 (터미널에서 이름 입력, 예: R2 = 빨강 2mL)
  + / -       노출 올리기/내리기
  [ / ]       네모 작게/크게
  l           수면 높이 보정: 지금 양(mL)을 입력 (눈금 보고 10·20·30mL 등 2개 이상)
  q           끝
저장: data/color/measure_YYYYMMDD.csv, 수면 보정 data/color/level_cal.json,
      네모 위치 data/color/box.json (다시 켜도 같은 자리), 기준(b) data/color/blank.json

수면 높이: 네모 가운데 세로줄을 위로 훑어서, 색이 있는(R·G·B 차이가 큰) 줄이 끝나는 곳을
수면으로 본다. 랙 판처럼 중간에 끊긴 곳(gap_px 이하)은 건너뛴다. 색소가 든 액체만 된다.
"""
import argparse
import csv
import json
import math
import os
import time
from collections import deque

import cv2
import numpy as np

GREEN, RED, CYAN, BLACK, WHITE = (0, 220, 0), (0, 0, 255), (255, 255, 0), (0, 0, 0), (255, 255, 255)
HIST = 30


def put(img, text, org, scale=0.6, color=CYAN, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def roi_stats(frame, cx, cy, half):
    """네모 안 BGR 중앙값과 표준편차, 포화(250 이상) 비율."""
    h, w = frame.shape[:2]
    x0, x1 = max(0, cx - half), min(w, cx + half)
    y0, y1 = max(0, cy - half), min(h, cy + half)
    patch = frame[y0:y1, x0:x1].reshape(-1, 3).astype(np.float32)
    med = np.median(patch, axis=0)
    std = patch.std(axis=0)
    sat = float((patch >= 250).any(axis=1).mean())
    return med, std, sat


def absorbance(blank_bgr, now_bgr):
    """A = log10(I0 / I), RGB 순서로."""
    b = np.maximum(np.asarray(blank_bgr, float), 1.0)
    n = np.maximum(np.asarray(now_bgr, float), 1.0)
    a = np.log10(b / n)
    return a[::-1]          # BGR -> RGB


def row_chroma(frame, cx, half_w, y0, y1):
    """세로줄(cx±half_w)의 줄마다 색 진하기 = 중앙값(max(RGB) - min(RGB))."""
    x0, x1 = max(0, cx - half_w), min(frame.shape[1], cx + half_w)
    strip = frame[y0:y1, x0:x1].astype(np.int16)
    c = strip.max(axis=2) - strip.min(axis=2)
    return np.median(c, axis=1)


def find_level(frame, cx, cy, half_w, gap_px=30, min_delta=10.0):
    """네모(cy)에서 위로 훑어 색 있는 액체의 맨 위 y. 없으면 None.

    배경(흰 종이·공기) 색 진하기 = 네모 위쪽 줄들의 하위 20% 값. 네모 높이 값과 배경의 가운데를
    기준으로, 기준보다 진한 줄이 끝나는 곳을 수면으로 본다. 중간에 gap_px 이하로 끊기면 건너뛴다
    (랙 판). 네모 높이가 배경보다 min_delta 이상 진하지 않으면 (투명한 물) None."""
    if cy <= 10:
        return None
    ch = row_chroma(frame, cx, half_w, 0, cy + 1)
    ref = float(np.median(ch[max(0, cy - 3):cy + 1]))
    base = float(np.percentile(ch[:cy], 20))
    if ref - base < min_delta:
        return None
    th = base + 0.5 * (ref - base)
    last = cy
    for y in range(cy, -1, -1):
        if ch[y] >= th:
            last = y
        elif last - y > gap_px:
            break
    return last


def load_cal(path):
    try:
        with open(path, encoding='utf-8') as f:
            return [tuple(p) for p in json.load(f)['points']]
    except (OSError, ValueError, KeyError):
        return []


def save_cal(path, pts):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'points': [list(p) for p in pts],
                   'note': '[수면 y(px), 양(mL)] - 카메라·튜브 자리가 바뀌면 다시 잰다'}, f, indent=1)


def load_box(path):
    try:
        with open(path, encoding='utf-8') as f:
            d = json.load(f)
        return int(d['cx']), int(d['cy']), int(d['half'])
    except (OSError, ValueError, KeyError):
        return None


def save_box(path, st):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'cx': st['cx'], 'cy': st['cy'], 'half': st['half']}, f)


def save_blank(path, blank_bgr, exposure, cam, res):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump({'bgr': [round(float(v), 2) for v in blank_bgr], 'exposure': exposure, 'cam': cam, 'res': res,
                   'at': time.strftime('%Y-%m-%d %H:%M:%S')}, f)


def load_blank(path):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def level_to_ml(pts, y):
    """보정점 2개 이상이면 직선으로 y -> mL."""
    if y is None or len(pts) < 2:
        return None
    ys = np.array([p[0] for p in pts], float)
    ml = np.array([p[1] for p in pts], float)
    if np.ptp(ys) < 1:
        return None
    a, b = np.polyfit(ys, ml, 1)
    return float(a * y + b)


class RemoteC922:
    """CAM_SERVER 가 있으면 cam_server 에서 C922 영상을 받는다 (12-29). 노출은 서버 값 (바꾸면 서버도 바뀜)."""

    def __init__(self, exposure=None, url=None):
        from cm_teach_test.cam_client import RemoteCam
        try:
            self.rc = RemoteCam('c922', url)
        except RuntimeError as e:
            raise SystemExit(str(e))
        self.exposure = float(self.rc.info.get('exposure', 96))
        if exposure is not None and abs(float(exposure) - self.exposure) > 0.5:
            self.set_exposure(exposure)

    def set_exposure(self, v):
        import urllib.request
        self.exposure = max(3.0, min(2047.0, float(v)))
        try:
            urllib.request.urlopen(f'{self.rc.base}/c922/exposure?v={self.exposure:g}', timeout=3).read()
        except OSError:
            pass

    def read(self):
        return self.rc.read()

    def close(self):
        pass


class Cam:
    def __new__(cls, *a, **k):
        # cam_server 가 켜져 있으면 카메라는 그쪽이 잡고 있다 → 거기서 받는다 (12-29)
        import sys as _sys
        _sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'cm_teach_test'))
        from cm_teach_test import cam_client
        url = cam_client.server_url()
        if url:
            print(f'C922: cam_server({url}) 에서 받아요')
            return RemoteC922(k.get('exposure', a[1] if len(a) > 1 else None), url)
        return super().__new__(cls)

    def __init__(self, index, exposure=None, w=1280, h=720):
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if not self.cap.isOpened():
            raise SystemExit(f'카메라 {index}를 열 수 없어요 (v4l2-ctl --list-devices 로 번호 확인)')
        # 자동 노출·자동 화이트밸런스 끄기 (매번 같은 조건으로 재기 위해)
        self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)          # V4L2: 1 = 수동
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        self.cap.set(cv2.CAP_PROP_WB_TEMPERATURE, 5000)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        self.exposure = float(exposure if exposure is not None else 150)
        self.set_exposure(self.exposure)
        for _ in range(10):
            self.cap.read()

    def set_exposure(self, v):
        self.exposure = max(3.0, min(2047.0, float(v)))
        self.cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)

    def read(self):
        ok, f = self.cap.read()
        return f if ok else None

    def close(self):
        self.cap.release()


def draw(frame, st, blank, exposure, hist, cal=None):
    out = frame.copy()
    h, w = out.shape[:2]
    cx, cy, half = st['cx'], st['cy'], st['half']
    med, std, sat = roi_stats(frame, cx, cy, half)
    color = RED if sat > 0.01 else GREEN
    cv2.rectangle(out, (cx - half, cy - half), (cx + half, cy + half), color, 2)
    r, g, b = med[2], med[1], med[0]
    put(out, f'RGB  {r:6.1f} {g:6.1f} {b:6.1f}   (spread {std.max():.1f})', (10, 32))
    put(out, f'exposure {exposure:.0f}   box {2 * half}px', (10, 60))
    if sat > 0.01:
        put(out, f'TOO BRIGHT {sat * 100:.0f}% - press - to lower exposure', (10, 88), 0.6, RED)
    if blank is None:
        put(out, 'press b with WATER tube to set blank', (10, 116), 0.7, RED)
    else:
        a = absorbance(blank, med)
        hist.append(a)
        jit = np.std(np.array(hist), axis=0).max() if len(hist) > 3 else float('nan')
        put(out, f'A  R {a[0]:+.3f}  G {a[1]:+.3f}  B {a[2]:+.3f}', (10, 120), 0.8, GREEN)
        put(out, f'jitter {jit:.3f}' if not math.isnan(jit) else 'jitter -', (10, 150))
    lv = find_level(frame, cx, cy, max(3, half // 2))
    st['level'] = lv
    st['ml'] = level_to_ml(cal or [], lv)
    if lv is not None:
        cv2.line(out, (cx - 3 * half, lv), (cx + 3 * half, lv), (0, 255, 255), 2)
        txt = f'level y={lv}' + (f'  ~{st["ml"]:.1f} mL' if st['ml'] is not None
                                 else f'  (press l to calibrate, {len(cal or [])}/2)')
        put(out, txt, (10, 178), 0.7, (0, 255, 255))
    else:
        put(out, 'level: - (needs colored liquid)', (10, 178), 0.6)
    put(out, 'dbl-click=move box  b=blank  s=save  l=level cal  +/- exposure  [ ] box  q=quit', (10, h - 14), 0.5)
    return out, med, std, sat


HEADER = ['time', 'label', 'R', 'G', 'B', 'A_R', 'A_G', 'A_B',
          'blank_R', 'blank_G', 'blank_B', 'spread', 'saturated', 'exposure', 'box_px',
          'level_px', 'level_ml']


def save_row(path, label, med, std, sat, blank, exposure, half, level=None, level_ml=None):
    if os.path.exists(path):
        with open(path, encoding='utf-8') as f:
            if f.readline().strip().split(',') != HEADER:      # 예전 형식 파일이면 새 파일로
                path = path.replace('.csv', '_v2.csv')
    new = not os.path.exists(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    a = absorbance(blank, med) if blank is not None else [float('nan')] * 3
    with open(path, 'a', newline='', encoding='utf-8') as f:
        wr = csv.writer(f)
        if new:
            wr.writerow(HEADER)
        bl = blank[::-1] if blank is not None else [float('nan')] * 3
        wr.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), label,
                     f'{med[2]:.2f}', f'{med[1]:.2f}', f'{med[0]:.2f}',
                     f'{a[0]:.4f}', f'{a[1]:.4f}', f'{a[2]:.4f}',
                     f'{bl[0]:.2f}', f'{bl[1]:.2f}', f'{bl[2]:.2f}',
                     f'{float(std.max()):.2f}', f'{sat:.3f}', f'{exposure:.0f}', 2 * half,
                     '' if level is None else level,
                     '' if level_ml is None else f'{level_ml:.2f}'])
    return a, path


def run_once(args):
    """창 없이 한 번: 기준 저장(--once-blank) 또는 재서 CSV 저장(--once LABEL). 'RESULT {json}' 을 찍는다."""
    bl = load_blank(args.blankfile)
    if args.once and bl is None:
        print('RESULT ' + json.dumps({'ok': False, 'error': f'기준이 없어요 ({args.blankfile}). 물 튜브로 b 또는 --once-blank'}, ensure_ascii=False))
        raise SystemExit(2)
    cam_i = args.cam if args.cam is not None else (bl or {}).get('cam', 0)
    res = args.res or (bl or {}).get('res') or '1280x720'
    expo = args.exposure if args.exposure is not None else (bl or {}).get('exposure', 150)
    w, h = (int(v) for v in str(res).lower().split('x'))
    box = load_box(args.boxfile)
    if box is None:
        print('RESULT ' + json.dumps({'ok': False, 'error': f'네모 위치가 없어요 ({args.boxfile}). 화면에서 더블클릭으로 정하세요'}, ensure_ascii=False))
        raise SystemExit(2)
    st = dict(cx=box[0], cy=box[1], half=box[2])
    cam = Cam(cam_i, expo, w, h)
    try:
        t_end = time.time() + max(0.0, args.wait)
        while time.time() < t_end:
            cam.read()
        meds, stds, sats, last = [], [], [], None
        for _ in range(max(1, args.frames)):
            f = cam.read()
            if f is None:
                continue
            med, std, sat = roi_stats(f, st['cx'], st['cy'], st['half'])
            meds.append(med); stds.append(std); sats.append(sat); last = f
        if not meds:
            print('RESULT ' + json.dumps({'ok': False, 'error': '영상을 못 읽었어요'}, ensure_ascii=False))
            raise SystemExit(2)
        med = np.median(np.array(meds), axis=0)
        std = np.median(np.array(stds), axis=0)
        sat = float(np.mean(sats))
        jit = float(np.std(np.array(meds), axis=0).max())
        rgb = [round(float(v), 1) for v in med[::-1]]
        if args.once_blank:
            save_blank(args.blankfile, med, cam.exposure, cam_i, res)
            print(f'기준(물) 저장: RGB {rgb}  노출 {cam.exposure:.0f}')
            print('RESULT ' + json.dumps({'ok': True, 'blank_rgb': rgb, 'jitter': round(jit, 2), 'saturated': sat}, ensure_ascii=False))
            return
        blank = np.array(bl['bgr'], float)
        lv = find_level(last, st['cx'], st['cy'], max(3, st['half'] // 2))
        ml = level_to_ml(load_cal(args.cal), lv)
        a, path = save_row(args.out, args.once, med, std, sat, blank, cam.exposure, st['half'], lv, ml)
        out = {'ok': True, 'label': args.once, 'rgb': rgb, 'A': [round(float(v), 4) for v in a],
               'blank_rgb': [round(float(v), 1) for v in blank[::-1]], 'level_ml': None if ml is None else round(ml, 1),
               'jitter': round(jit, 2), 'saturated': sat, 'csv': path}
        print(f'저장 {args.once}: RGB {rgb}  A {out["A"]}' + ('' if ml is None else f'  양 약 {ml:.1f}mL'))
        print('RESULT ' + json.dumps(out, ensure_ascii=False))
    finally:
        cam.close()


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--cam', type=int, default=None, help='카메라 번호 (기본 0, --once 는 blank.json 값)')
    ap.add_argument('--exposure', type=float, default=None, help='노출 (기본 150, 자동 끔)')
    ap.add_argument('--box', type=int, default=40, help='네모 한 변 px')
    ap.add_argument('--res', default=None, help='해상도, 예: 1920x1080 (기본 1280x720, --once 는 blank.json 값)')
    ap.add_argument('--image', help='사진으로 확인')
    ap.add_argument('--out', default=time.strftime('data/color/measure_%Y%m%d.csv'))
    ap.add_argument('--cal', default='data/color/level_cal.json', help='수면 높이 보정 파일')
    ap.add_argument('--boxfile', default='data/color/box.json', help='네모 위치 기억 파일')
    ap.add_argument('--blankfile', default='data/color/blank.json', help='기준(물) 기억 파일')
    ap.add_argument('--once', metavar='LABEL', help='창 없이 한 번 재서 저장하고 끝')
    ap.add_argument('--once-blank', action='store_true', help='창 없이 기준(물)만 저장하고 끝')
    ap.add_argument('--frames', type=int, default=30, help='--once 에서 평균 낼 장 수')
    ap.add_argument('--wait', type=float, default=2.0, help='--once 에서 재기 전 기다리는 초 (출렁임)')
    args = ap.parse_args(argv)
    if args.once or args.once_blank:
        return run_once(args)
    args.cam = 0 if args.cam is None else args.cam
    args.res = args.res or '1280x720'
    hist = deque(maxlen=HIST)

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f'사진을 못 읽었어요: {args.image}')
        st = dict(cx=img.shape[1] // 2, cy=img.shape[0] // 2, half=args.box // 2)
        out, med, _, _ = draw(img, st, None, 0, hist, load_cal(args.cal))
        cv2.imwrite(args.image.rsplit('.', 1)[0] + '_color.png', out)
        print('RGB', [round(float(v), 1) for v in med[::-1]], 'level', st['level'], 'ml', st['ml'])
        return

    w, h = (int(v) for v in args.res.lower().split('x'))
    cam = Cam(args.cam, args.exposure, w, h)
    f = cam.read()
    if f is None:
        raise SystemExit('영상을 못 읽었어요')
    print(f'해상도 {f.shape[1]}x{f.shape[0]}')
    st = dict(cx=f.shape[1] // 2, cy=f.shape[0] // 2, half=args.box // 2)
    saved = load_box(args.boxfile)
    if saved:
        st['cx'], st['cy'], st['half'] = saved
        print(f'네모 위치 불러옴: x={st["cx"]} y={st["cy"]} 크기 {2 * st["half"]}px ({args.boxfile})')
    blank = None
    blank_ref = [None]
    cal = load_cal(args.cal)
    if cal:
        print(f'수면 보정점 {len(cal)}개 불러옴 ({args.cal})')

    def on_mouse(ev, x, y, flags, _):
        if ev == cv2.EVENT_LBUTTONDBLCLK:          # 더블클릭만 (그냥 클릭은 창 선택용)
            st['cx'], st['cy'] = x, y
            hist.clear()
            save_box(args.boxfile, st)
            warn = '  ← 기준(b)을 다시 잡으세요' if blank_ref[0] is not None else ''
            print(f'네모 위치 x={x} y={y} (기억함){warn}')

    cv2.namedWindow('color_measure', cv2.WINDOW_NORMAL)
    cv2.setMouseCallback('color_measure', on_mouse)
    print(__doc__.split('키:')[1])
    try:
        while True:
            f = cam.read()
            if f is None:
                continue
            view, med, std, sat = draw(f, st, blank, cam.exposure, hist, cal)
            cv2.imshow('color_measure', view)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                break
            if k == ord('b'):
                blank = med.copy()
                blank_ref[0] = blank
                hist.clear()
                save_blank(args.blankfile, blank, cam.exposure, args.cam, args.res)
                print(f'기준(물) 저장: RGB {med[2]:.1f} {med[1]:.1f} {med[0]:.1f}  노출 {cam.exposure:.0f}')
            if k == ord('s'):
                label = input('이름 (예: W, R2, B4, R2B2): ').strip() or 'sample'
                a, path = save_row(args.out, label, med, std, sat, blank, cam.exposure, st['half'],
                                   st.get('level'), st.get('ml'))
                lvtxt = '' if st.get('ml') is None else f'  양 약 {st["ml"]:.1f}mL'
                print(f'저장 {label}: A_R {a[0]:+.3f} A_G {a[1]:+.3f} A_B {a[2]:+.3f}{lvtxt} → {path}')
            if k == ord('l'):
                if st.get('level') is None:
                    print('수면을 못 찾았어요 (색소가 든 액체, 네모가 액체 안에 있어야 해요)')
                else:
                    v = input(f'수면 y={st["level"]} 일 때 양(mL, 눈금 보고)? 비우면 취소, c = 보정 지우기: ').strip()
                    if v.lower() == 'c':
                        cal = []
                        save_cal(args.cal, cal)
                        print('보정점을 지웠어요')
                    elif v:
                        cal.append((int(st['level']), float(v)))
                        save_cal(args.cal, cal)
                        print(f'보정점 {len(cal)}개: {cal}')
            if k in (ord('+'), ord('=')):
                cam.set_exposure(cam.exposure * 1.25)
                hist.clear()
            if k == ord('-'):
                cam.set_exposure(cam.exposure / 1.25)
                hist.clear()
            if k == ord('['):
                st['half'] = max(5, st['half'] - 5)
                save_box(args.boxfile, st)
            if k == ord(']'):
                st['half'] = min(200, st['half'] + 5)
                save_box(args.boxfile, st)
    finally:
        cam.close()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
