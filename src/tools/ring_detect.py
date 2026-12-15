"""튜브 입구의 검은 고리 찾기 (순수 함수, 사진으로 시험 가능).

검은 띠(매직·테이프)를 두른 튜브를 위에서 보면 밝은 배경 위의 검은 고리(또는 안쪽까지
어두우면 검은 원판)로 보인다. 어두운 영역의 윤곽선에 타원을 맞춰서:
  - 크기: 실제 지름(ring_mm)과 거리 범위로 계산한 픽셀 반지름 안
  - 둥근 정도: 타원의 짧은 축 / 긴 축
  - 꽉 찬 정도: 윤곽 넓이 / 타원 넓이
  - 고리 여부: 안쪽에 같은 중심의 구멍이 있으면 가산점
  - 어두운 정도: 띠 부분 평균 밝기
로 점수를 매겨 가장 좋은 것을 고른다.
"""
import math

import cv2
import numpy as np


def auto_thresh(gray):
    """아주 어두운 것만: 가장 어두운 1% 와 중앙값 사이의 35% 지점.
    (Otsu 는 랙 구멍 그늘 같은 회색까지 검정으로 잡는다)"""
    lo, med = np.percentile(gray, 1), np.percentile(gray, 50)
    return int(lo + 0.35 * (med - lo))


def dark_mask(gray, thresh=None):
    """어두운 곳 = 255. thresh 가 없으면 auto_thresh."""
    g = cv2.GaussianBlur(gray, (5, 5), 0)
    t = auto_thresh(g) if thresh is None else int(thresh)
    _, m = cv2.threshold(g, t, 255, cv2.THRESH_BINARY_INV)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, k)


def radius_range_px(fx, ring_mm, zmin_mm, zmax_mm):
    return fx * ring_mm / 2.0 / zmax_mm, fx * ring_mm / 2.0 / zmin_mm


def find_rings(gray, fx, ring_mm=30.0, zmin_mm=100.0, zmax_mm=450.0, thresh=None):
    """-> (후보 목록(점수 높은 순), 마스크). 후보: dict(center, r, axes, angle, roundness,
    fill, is_ring, darkness, score)."""
    mask = dark_mask(gray, thresh)
    cnts, hier = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    rmin, rmax = radius_range_px(fx, ring_mm, zmin_mm, zmax_mm)
    out = []
    if hier is None:
        return out, mask
    hier = hier[0]
    for i, c in enumerate(cnts):
        if hier[i][3] != -1 or len(c) < 20:          # 바깥 윤곽만
            continue
        (cx, cy), (w, h), ang = cv2.fitEllipse(c)
        r = (w + h) / 4.0
        if not rmin * 0.8 <= r <= rmax * 1.2:
            continue
        roundness = min(w, h) / max(w, h)
        area = cv2.contourArea(c)
        fill = area / (math.pi * w * h / 4.0)
        if roundness < 0.75 or fill < 0.6:
            continue
        # 안쪽 구멍(같은 중심) 찾기
        is_ring, r_in = False, 0.0
        j = hier[i][2]
        while j != -1:
            if len(cnts[j]) >= 10:
                (ix, iy), (iw, ih), _ = cv2.fitEllipse(cnts[j])
                ri = (iw + ih) / 4.0
                if math.hypot(ix - cx, iy - cy) < 0.15 * r and 0.3 * r < ri < 0.95 * r:
                    is_ring, r_in = True, ri
                    break
            j = hier[j][0]
        band = np.zeros_like(mask)
        cv2.drawContours(band, [c], -1, 255, -1)
        darkness = 255.0 - float(cv2.mean(gray, mask=band)[0])
        score = roundness * 2 + min(fill, 1.0) + (1.0 if is_ring else 0.0) + darkness / 255.0
        out.append(dict(center=(float(cx), float(cy)), r=float(r), r_in=float(r_in),
                        axes=(float(w), float(h)), angle=float(ang), roundness=float(roundness),
                        fill=float(fill), is_ring=is_ring, darkness=darkness, score=float(score)))
    out.sort(key=lambda d: -d['score'])
    return out, mask


def to_camera_mm(center_px, r_px, K, ring_mm):
    """원 크기로 거리를 추정해서 카메라 광학 좌표 (x 오른쪽, y 아래, z 앞) mm."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    z = fx * ring_mm / 2.0 / r_px
    return np.array([(center_px[0] - cx) * z / fx, (center_px[1] - cy) * z / fy, z])
