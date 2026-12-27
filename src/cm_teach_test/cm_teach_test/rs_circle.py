"""D435 컬러 영상에서 지름을 아는 색 동그라미(예: 초록 튜브 뚜껑 31mm)를 찾아 광학 좌표계 위치를 구한다.

깊이는 안 쓴다: 실제 지름(mm)과 영상 속 지름(px)으로 거리를 잰다 (ArUco 가 크기로 거리를 재는 것과 같다).
  Z = fx · 지름mm / 지름px,  X = (u − cx)·Z/fx,  Y = (v − cy)·Z/fy
둥글어서 방향은 없다 → 회전은 단위 행렬 (같은 LOOK 자세에서 보면 yaw 차이 0).
"""
import os
import time

import cv2
import numpy as np


def mask_hsv(img, lo, hi):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)


def find_circles(img, lo, hi, min_px=25, max_px=400, min_round=0.7):
    """-> [(u, v, 지름px, 둥근 정도)] 큰 것부터."""
    m = mask_hsv(img, lo, hi)
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cs:
        area = cv2.contourArea(c)
        per = cv2.arcLength(c, True)
        if area < 50 or per <= 0:
            continue
        rnd = 4 * np.pi * area / (per * per)
        if len(c) >= 5:
            (u, v), (a, b), _ = cv2.fitEllipse(c)
            d = max(a, b)                # 비스듬히 봐도 긴 지름은 실제 지름에 가깝다
        else:
            (u, v), r = cv2.minEnclosingCircle(c)
            d = 2 * r
        if min_px <= d <= max_px and rnd >= min_round:
            out.append((float(u), float(v), float(d), float(rnd)))
    out.sort(key=lambda t: -t[2])
    return out


def to_opt(u, v, d_px, K, diameter_mm):
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    z = fx * diameter_mm / d_px
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


def look(cam, diameter_mm, n_frames, lo, hi, min_px=25, max_px=400, min_round=0.7, save_dir=None):
    """rs_marker.look 과 같은 모양의 결과: dict(n_ok, n_total, T_opt_marker, side_px(=지름px), image_path)."""
    imgs = cam.frames(n_frames)
    ps, ds, last = [], [], None
    for img in imgs:
        cs = find_circles(img, lo, hi, min_px, max_px, min_round)
        if not cs:
            continue
        u, v, d, _ = cs[0]
        ps.append(to_opt(u, v, d, cam.K, diameter_mm))
        ds.append(d)
        last = (img, (u, v, d))
    T = None
    if ps:
        T = np.eye(4)
        T[:3, 3] = np.median(np.array(ps), axis=0)
    res = dict(n_ok=len(ps), n_total=len(imgs), T_opt_marker=T,
               side_px=float(np.median(ds)) if ds else 0.0, image_path=None)
    if save_dir:
        os.makedirs(save_dir, exist_ok=True)
        img = (last[0] if last else imgs[-1]).copy()
        if last:
            u, v, d = last[1]
            cv2.circle(img, (int(u), int(v)), int(d / 2), (0, 255, 0), 3)
        path = os.path.join(save_dir, time.strftime('look_%Y%m%d_%H%M%S.png'))
        cv2.imwrite(path, img)
        res['image_path'] = path
    return res
