"""옆에서 본 튜브의 검은 띠 찾기 (순수 함수, 사진으로 시험 가능).

튜브 둘레에 칠한 검은 띠는 옆에서 보면 가로 막대로 보인다. 막대의 줄마다
왼쪽 끝과 오른쪽 끝을 찾아서
  - 좌우 중심 = 줄별 가운데의 중앙값
  - 폭 = 줄별 폭의 중앙값  → 실제 지름(tube_mm)으로 거리 계산
을 구한다. 위·아래 가장자리 줄은 둥글게 휘어서 빼고 가운데 줄만 쓴다.
"""
import cv2
import numpy as np


def dark_mask(gray, thresh=100):
    g = cv2.GaussianBlur(gray, (5, 5), 0)
    _, m = cv2.threshold(g, int(thresh), 255, cv2.THRESH_BINARY_INV)
    k = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, k)


def width_range_px(fx, tube_mm, zmin_mm, zmax_mm):
    return fx * tube_mm / zmax_mm, fx * tube_mm / zmin_mm


def find_bands(gray, fx, tube_mm=30.0, zmin_mm=100.0, zmax_mm=450.0, thresh=100,
               min_h_px=4, cx_img=None):
    """-> (후보 목록, 마스크). 후보: dict(left, right, center, width, top, bottom, row_y,
    rect, straight, rows, score). 화면 가운데에 가까운 것이 앞."""
    mask = dark_mask(gray, thresh)
    wmin, wmax = width_range_px(fx, tube_mm, zmin_mm, zmax_mm)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    if cx_img is None:
        cx_img = gray.shape[1] / 2.0
    out = []
    for i in range(1, n):
        x, y, w, h, area = stats[i]
        if h < min_h_px or not wmin * 0.85 <= w <= wmax * 1.15:
            continue
        if w < 1.2 * h:                                # 가로 막대가 아님 (세로로 길쭉)
            continue
        sub = lab[y:y + h, x:x + w] == i
        lefts, rights, ys = [], [], []
        for r in range(int(h * 0.2), max(int(h * 0.8), int(h * 0.2) + 1)):
            cols = np.flatnonzero(sub[r])
            # 위에서 비스듬히 보면 띠가 타원 고리처럼 보여 가운데가 빈다 → 양 끝만 본다
            if cols.size == 0 or cols[-1] - cols[0] + 1 < 0.8 * w:
                continue
            lefts.append(x + cols[0])
            rights.append(x + cols[-1] + 1)
            ys.append(y + r)
        if len(ys) < 2:
            continue
        lefts, rights = np.array(lefts, float), np.array(rights, float)
        centers, widths = (lefts + rights) / 2, rights - lefts
        # 옆면 띠는 줄마다 폭이 같고, 타원 고리는 가장 넓은 줄이 진짜 지름 → 넓은 줄들만 쓴다
        wide = widths >= np.percentile(widths, 90) - 2
        c, wd = float(np.median(centers[wide])), float(np.median(widths[wide]))
        if not wmin * 0.85 <= wd <= wmax * 1.15:
            continue
        # 기울기: 줄별 중심이 위아래로 얼마나 옆으로 흐르는지 (px/px)
        slope = float(np.polyfit(np.array(ys, float), centers, 1)[0]) if len(ys) >= 3 else 0.0
        if abs(slope) > 0.2 or np.std(widths) > 0.15 * wd:   # 줄마다 들쭉날쭉 = 튜브 아님
            continue
        out.append(dict(left=float(np.median(lefts)), right=float(np.median(rights)),
                        center=c, width=wd, top=int(y), bottom=int(y + h),
                        row_y=float(np.mean(np.array(ys)[wide])), rect=(int(x), int(y), int(w), int(h)),
                        slope=slope, spread=float(np.std(centers)), rows=len(ys),
                        score=-abs(c - cx_img)))
    out.sort(key=lambda d: -d['score'])
    return out, mask


def to_camera_mm(center_u, row_v, width_px, K, tube_mm):
    """폭으로 거리 추정 → 카메라 광학 좌표 (x 오른쪽, y 아래, z 앞) mm."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    z = fx * tube_mm / width_px
    return np.array([(center_u - cx) * z / fx, (row_v - cy) * z / fy, z])
