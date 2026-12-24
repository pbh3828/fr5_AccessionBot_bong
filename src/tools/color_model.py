#!/usr/bin/env python3
"""색 모델: 측정 CSV로 색소별 흡광 계수를 맞추고, 목표 카메라 RGB → 색소 mL 계산.

라벨 규칙: 물 base_ml(기본 20mL)에 색소를 부은 양.  예) B4 = 파랑 4mL, R4Y4 = 빨강 4 + 노랑 4.
같은 라벨이 여러 번 있으면 마지막 것을 씀(나중에 다시 잰 값이 우선).

모델:  A_c = sum_d k[d][c] * (v_d / V)      V = base_ml + sum v_d
목표:  A_c = log10(blank_c / target_c)   → v_d >= 0 를 비음수 최소제곱으로 풂.

사용:
  python3 src/tools/color_model.py fit  data/color/measure_20261224.csv
  python3 src/tools/color_model.py mix  --target 101,134,103
  python3 src/tools/color_model.py pred --ml R=4,Y=4
  python3 src/tools/color_model.py palette
"""
import argparse, csv, itertools, json, math, re, sys
from pathlib import Path

import numpy as np

DYES = ['R', 'B', 'Y']          # 빨강, 파랑, 노랑
CH = ['R', 'G', 'B']
DEFAULT_MODEL = 'data/color/color_model.json'


def parse_label(label):
    """'R4B4' -> {'R':4,'B':4}.  W / 모르는 라벨은 None."""
    label = label.strip().upper()
    parts = re.findall(r'([RBY])(\d+(?:\.\d+)?)', label)
    if not parts or ''.join(a + b for a, b in parts) != label:
        return None
    out = {}
    for d, v in parts:
        out[d] = out.get(d, 0.0) + float(v)
    return out


def fractions(ml, base_ml):
    V = base_ml + sum(ml.values())
    return np.array([ml.get(d, 0.0) / V for d in DYES])


def load_rows(path, a_max):
    rows = {}
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            ml = parse_label(r['label'])
            if ml is None:
                continue
            try:
                A = np.array([float(r['A_' + c]) for c in CH])
            except ValueError:
                continue
            if not np.all(np.isfinite(A)) or A.max() > a_max:
                continue          # 포화(너무 진함) 제외
            rows[r['label'].strip().upper()] = (ml, A)   # 마지막 것이 덮어씀
    return rows


def fit(rows, base_ml):
    labels = sorted(rows)
    F = np.array([fractions(rows[l][0], base_ml) for l in labels])   # n x 3
    A = np.array([rows[l][1] for l in labels])                        # n x 3
    K = np.zeros((3, 3))           # K[d][c]
    for c in range(3):
        K[:, c] = nnls(F, A[:, c])
    return labels, F, A, K


def nnls(M, y, iters=2000):
    """작은 문제용 비음수 최소제곱 (scipy 없이)."""
    try:
        from scipy.optimize import nnls as _n
        return _n(M, y)[0]
    except Exception:
        pass
    x = np.zeros(M.shape[1])
    L = np.linalg.norm(M, 2) ** 2 + 1e-12
    for _ in range(iters):
        x = np.maximum(0.0, x - (M.T @ (M @ x - y)) / L)
    return x


def predict(K, ml, base_ml):
    return fractions(ml, base_ml) @ K


def solve_ml(K, A_target, base_ml, max_total, step):
    """목표 흡광도 → 각 색소 mL.  step 단위로 전부 찾아 가장 가까운 것."""
    best = None
    n = int(round(max_total / step))
    for a in range(n + 1):
        for b in range(n + 1 - a):
            for c in range(n + 1 - a - b):
                ml = {'R': a * step, 'B': b * step, 'Y': c * step}
                err = float(np.sum((predict(K, ml, base_ml) - A_target) ** 2))
                if best is None or err < best[0]:
                    best = (err, ml)
    return best[1], math.sqrt(best[0] / 3)


def a_to_rgb(A, blank):
    return np.asarray(blank) / (10.0 ** np.asarray(A))


def rgb_to_a(rgb, blank):
    rgb = np.maximum(np.asarray(rgb, float), 1.0)
    return np.log10(np.asarray(blank) / rgb)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['fit', 'mix', 'pred', 'palette'])
    ap.add_argument('csv', nargs='?')
    ap.add_argument('--model', default=DEFAULT_MODEL)
    ap.add_argument('--base', type=float, default=20.0, help='처음 물 mL')
    ap.add_argument('--amax', type=float, default=1.0, help='이보다 큰 A는 포화로 보고 제외')
    ap.add_argument('--target', help='목표 카메라 RGB, 예: 101,134,103')
    ap.add_argument('--ml', help='예측할 조합, 예: R=4,Y=4')
    ap.add_argument('--max-total', type=float, default=10.0, help='색소 합계 최대 mL')
    ap.add_argument('--step', type=float, default=0.5, help='mL 단위')
    a = ap.parse_args()

    if a.cmd == 'fit':
        if not a.csv:
            sys.exit('CSV 경로를 주세요')
        rows = load_rows(a.csv, a.amax)
        labels, F, A, K = fit(rows, a.base)
        # 기준(물) RGB: CSV 마지막 blank
        with open(a.csv, newline='') as f:
            last = list(csv.DictReader(f))[-1]
        blank = [float(last['blank_' + c]) for c in CH]
        print('색소별 계수 k (A = k × 색소비율)')
        print('        A_R     A_G     A_B')
        for i, d in enumerate(DYES):
            print(f'  {d}   ' + '  '.join(f'{v:6.3f}' for v in K[i]))
        print('\n라벨     실제 A(R,G,B)          예측 A(R,G,B)          차이')
        for l, f_, A_ in zip(labels, F, A):
            P = f_ @ K
            print(f'  {l:6s} ' + ' '.join(f'{v:6.3f}' for v in A_) + '   '
                  + ' '.join(f'{v:6.3f}' for v in P) + f'   {np.abs(P - A_).max():.3f}')
        Path(a.model).parent.mkdir(parents=True, exist_ok=True)
        json.dump({'dyes': DYES, 'K': K.tolist(), 'base_ml': a.base, 'blank': blank,
                   'source': a.csv, 'labels': labels}, open(a.model, 'w'), indent=1)
        print(f'\n저장 → {a.model}  (기준 RGB {blank})')
        return

    m = json.load(open(a.model))
    K = np.array(m['K']); base = m['base_ml']; blank = m['blank']

    if a.cmd == 'pred':
        ml = {k.strip().upper(): float(v) for k, v in (p.split('=') for p in a.ml.split(','))}
        A_ = predict(K, ml, base)
        rgb = a_to_rgb(A_, blank)
        print(f'예측 A {np.round(A_, 3)}  → 카메라 RGB 약 {np.round(rgb).astype(int)}')
    elif a.cmd == 'mix':
        tgt = [float(v) for v in a.target.split(',')]
        A_t = rgb_to_a(tgt, blank)
        ml, rms = solve_ml(K, A_t, base, a.max_total, a.step)
        A_p = predict(K, ml, base)
        print(f'목표 RGB {tgt}  → A {np.round(A_t, 3)}')
        print(f'레시피: 물 {base:g}mL + 빨강 {ml["R"]:g} + 파랑 {ml["B"]:g} + 노랑 {ml["Y"]:g} mL'
              f'  (합계 {base + sum(ml.values()):g}mL)')
        print(f'예상 RGB {np.round(a_to_rgb(A_p, blank)).astype(int)}   오차(A) {rms:.3f}')
    elif a.cmd == 'palette':
        print('만들 수 있는 색 예시 (2mL 단위)')
        for r, b, y in itertools.product([0, 2, 4, 6], repeat=3):
            if r + b + y == 0 or r + b + y > a.max_total:
                continue
            ml = {'R': r, 'B': b, 'Y': y}
            rgb = np.round(a_to_rgb(predict(K, ml, base), blank)).astype(int)
            print(f'  R{r} B{b} Y{y}  → RGB {rgb}')


if __name__ == '__main__':
    main()
