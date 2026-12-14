"""조색 계산 (P05 3절). ROS를 import하지 않는 순수 함수.

모델: A = A0 + E·c
  A  측정한 흡광도 (R, G, B 채널)            shape (3,)
  A0 물만 든 튜브의 흡광도                    shape (3,)
  E  염료별 흡광 계수, 행 = 채널(R,G,B), 열 = 염료(R,B,Y)   shape (3, 3)
  c  염료 부피 비율 (c_R, c_B, c_Y), 물 c_W = 1 - Σc

원료 배열은 항상 R, B, Y, W 순서다.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import nnls
from skimage.color import rgb2lab

SOURCES = ('R', 'B', 'Y', 'W')
DYES = ('R', 'B', 'Y')
RATIO_MIN = 1e-4


@dataclass
class Recipe:
    """msg/Recipe와 같은 필드. 노드가 메시지로 바꾼다."""
    add_ml: list = field(default_factory=lambda: [0.0] * 4)        # R, B, Y, W
    composition: list = field(default_factory=lambda: [0.0] * 4)   # R, B, Y, W
    total_ml: float = 0.0
    predicted_delta_e: float = -1.0
    feasible: bool = True
    reason: str = ''


# ---------------------------------------------------------------- 색 변환

def srgb_to_linear(rgb8):
    """0~255 sRGB -> 0~1 선형 RGB."""
    v = np.asarray(rgb8, dtype=float) / 255.0
    return np.where(v <= 0.04045, v / 12.92, ((v + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(lin):
    """0~1 선형 RGB -> 0~1 sRGB (감마 적용)."""
    v = np.clip(np.asarray(lin, dtype=float), 0.0, 1.0)
    return np.where(v <= 0.0031308, v * 12.92, 1.055 * v ** (1 / 2.4) - 0.055)


def _ratio(tube_rgb, white_rgb):
    t = srgb_to_linear(tube_rgb)
    w = np.maximum(srgb_to_linear(white_rgb), 1e-9)
    return np.clip(t / w, RATIO_MIN, 1.0)


def absorbance(tube_rgb, white_rgb):
    """튜브 ROI 평균과 백라이트 ROI 평균(0~255) -> 채널별 흡광도 A = -log10(t/w)."""
    return -np.log10(_ratio(tube_rgb, white_rgb))


def transmittance_to_lab(trans):
    """백라이트 기준 투과율(선형, 0~1) -> Lab. 백라이트를 흰색으로 맞춘 색."""
    srgb = linear_to_srgb(trans).reshape(1, 1, 3)
    return rgb2lab(srgb).reshape(3)


def to_lab(tube_rgb, white_rgb):
    return transmittance_to_lab(_ratio(tube_rgb, white_rgb))


def absorbance_to_lab(a):
    return transmittance_to_lab(10.0 ** (-np.asarray(a, dtype=float)))


def delta_e(lab1, lab2):
    """CIE76."""
    return float(np.linalg.norm(np.asarray(lab1, float) - np.asarray(lab2, float)))


# ---------------------------------------------------------------- 모델

def _a_vec(row):
    return np.array([row['A_r'], row['A_g'], row['A_b']], dtype=float)


def _ml_vec(row):
    return np.array([row['R_ml'], row['B_ml'], row['Y_ml'], row['W_ml']], dtype=float)


def fit_a0(samples):
    """물만 든 시료(R=B=Y=0)의 흡광도 평균 -> A0."""
    water = [_a_vec(s) for s in samples if np.all(_ml_vec(s)[:3] == 0)]
    if not water:
        raise ValueError('물만 든 시료가 없어요 (A0를 구할 수 없음)')
    return np.mean(water, axis=0)


def fit_eps(samples, a0):
    """염료 하나만 희석한 시료들로 E를 맞춘다.

    samples: dict 목록 (키 R_ml, B_ml, Y_ml, W_ml, A_r, A_g, A_b)
    반환: (E 3x3, r2 3개). 채널별로 원점을 지나는 직선 ε = Σc·(A−A0) / Σc²
    """
    a0 = np.asarray(a0, dtype=float)
    E = np.zeros((3, 3))
    r2 = np.zeros(3)
    for i in range(3):
        cs, ys = [], []
        for s in samples:
            ml = _ml_vec(s)
            dye = ml[:3]
            if dye[i] > 0 and np.count_nonzero(dye) == 1:
                cs.append(dye[i] / ml.sum())
                ys.append(_a_vec(s) - a0)
        if len(cs) < 2:
            raise ValueError(f'염료 {DYES[i]}의 희석 시료가 2개보다 적어요')
        c = np.array(cs)
        y = np.array(ys)                       # (n, 3)
        eps = (c[:, None] * y).sum(axis=0) / (c ** 2).sum()
        E[:, i] = eps
        pred = c[:, None] * eps
        ss_res = ((y - pred) ** 2).sum()
        ss_tot = ((y - y.mean(axis=0)) ** 2).sum()
        r2[i] = 1.0 - ss_res / ss_tot if ss_tot > 0 else 1.0
    return E, r2


def composition(a, a0, E):
    """A -> (c 3개, 잔차). Σc > 1이면 원액보다 진한 색이라 Σc로 나눠 1로 맞춘다."""
    c, resid = nnls(np.asarray(E, float), np.asarray(a, float) - np.asarray(a0, float))
    s = c.sum()
    if s > 1.0:
        c = c / s
    return c, float(resid)


def predict_lab(c, a0, E, white=None):
    """c -> 예측 Lab. 측정 Lab도 백라이트 기준이라 white는 쓰지 않는다 (P05 시그니처 유지)."""
    a = np.asarray(a0, float) + np.asarray(E, float) @ np.asarray(c, float)
    return absorbance_to_lab(a)


def _full(c):
    """염료 비율 3개 -> R, B, Y, W 4개."""
    c = np.asarray(c, float)
    return np.append(c, max(0.0, 1.0 - c.sum()))


def _round_ml(v, min_ml):
    v = np.where(v < min_ml, 0.0, v)
    return np.round(v, 1)


# ---------------------------------------------------------------- 레시피

def initial_recipe(target_a, a0, E, p):
    """처음 부피 (P05 3.3). p: color.yaml dict (total_ml, min_ml, infeasible_delta_e)."""
    c, _ = composition(target_a, a0, E)
    f = _full(c)
    vol = _round_ml(p['total_ml'] * f, p['min_ml'])
    total = float(vol.sum())

    r = Recipe(composition=f.tolist(), total_ml=total)
    if total <= 0:
        r.feasible, r.reason = False, '만들 수 없는 색'
        return r
    c_round = vol[:3] / total
    r.add_ml = vol.tolist()
    r.predicted_delta_e = delta_e(predict_lab(c_round, a0, E), absorbance_to_lab(target_a))
    if r.predicted_delta_e > p['infeasible_delta_e']:
        r.feasible, r.reason = False, '만들 수 없는 색'
    return r


def correction_recipe(target_a, result_a, mix_total, a0, E, p):
    """보정량 (P05 3.4). 더하기만 한다. p: min_ml, mix_max_ml."""
    f = _full(composition(target_a, a0, E)[0])
    g = _full(composition(result_a, a0, E)[0])
    x0 = mix_total * g

    pos = f > 1e-9
    v_new = float(np.max(x0[pos] / f[pos]))
    dx = np.maximum(f * v_new - x0, 0.0)
    add = _round_ml(dx, p['min_ml'])

    r = Recipe(add_ml=add.tolist(), composition=f.tolist(), total_ml=v_new,
               predicted_delta_e=-1.0)
    reasons = []
    wrong = [SOURCES[i] for i in range(4) if not pos[i] and x0[i] >= p['min_ml'] / 2]
    if wrong:
        reasons.append('들어가면 안 되는 원료가 들어감: ' + ','.join(wrong))
    if v_new > p['mix_max_ml']:
        r.feasible = False
        reasons.insert(0, '넘침 위험')
    elif np.all(dx < p['min_ml']):
        r.feasible = False
        reasons.insert(0, '더할 양이 너무 적음')
    r.reason = '; '.join(reasons)
    return r
