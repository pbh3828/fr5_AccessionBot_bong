"""검사 사진 측정 (P05 4.2, 4.3). 순수 함수: 이미지 파일로 시험할 수 있다.

이미지는 RGB 순서 uint8 (H, W, 3). ROI는 [x, y, w, h] 픽셀.
흡광도·Lab 계산은 color_model.core를 쓴다.
"""
import numpy as np

from color_model import core


def crop(img, roi):
    x, y, w, h = (int(v) for v in roi)
    return img[y:y + h, x:x + w]


def roi_median(img, roi):
    """ROI 안 채널별 중앙값 (기포·반사에 덜 흔들림). -> (3,) float."""
    return np.median(crop(img, roi).reshape(-1, 3), axis=0).astype(float)


def average_frames(frames):
    return np.mean(np.stack([f.astype(np.float32) for f in frames]), axis=0)


def measure(img, tube_roi, white_roi, white_saturation=250):
    """-> dict(tube_rgb, white_rgb, absorbance, lab) 또는 None(백라이트 포화)."""
    tube = roi_median(img, tube_roi)
    white = roi_median(img, white_roi)
    if np.median(white) > white_saturation:
        return None
    return dict(tube_rgb=tube, white_rgb=white,
                absorbance=core.absorbance(tube, white), lab=core.to_lab(tube, white))


def find_meniscus_row(img, strip_roi):
    """세로 띠에서 행마다 밝기 평균 -> 아래로 갈 때 밝기 변화가 가장 큰 행 (띠 기준이 아닌 이미지 행)."""
    strip = crop(img, strip_roi).astype(float).mean(axis=2)   # (h, w) 밝기
    prof = strip.mean(axis=1)
    if len(prof) < 3:
        return None
    grad = np.abs(np.diff(prof))
    return int(strip_roi[1] + np.argmax(grad) + 1)       # 밝기가 바뀐 첫 행


def row_to_ml(row, level_cal):
    """level_cal: [[row_px, mL], ...]. 직선 보간 (행이 아래로 갈수록 mL가 작다)."""
    cal = sorted(level_cal, key=lambda p: p[0])
    rows = [p[0] for p in cal]
    mls = [p[1] for p in cal]
    return float(np.interp(row, rows, mls))


def draw_rois(img, rois, row=None):
    """디버그 영상: ROI 테두리와 액면 선. 원본은 바꾸지 않는다."""
    out = img.copy()
    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255)]
    for roi, col in zip(rois, colors):
        if roi is None:
            continue
        x, y, w, h = (int(v) for v in roi)
        out[y:y + 2, x:x + w] = col
        out[y + h - 2:y + h, x:x + w] = col
        out[y:y + h, x:x + 2] = col
        out[y:y + h, x + w - 2:x + w] = col
    if row is not None:
        out[max(0, row - 1):row + 1, :] = (255, 255, 0)
    return out
