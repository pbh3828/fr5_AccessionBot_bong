"""ε 맞추기 도구 (P05 3.5).

ros2 run color_model fit_eps --samples data/samples.csv --out src/color_bringup/config/eps.yaml

samples.csv 열: sample,R_ml,B_ml,Y_ml,W_ml,A_r,A_g,A_b,L,a,b
  W만 든 시료 -> A0, 염료 하나만 희석한 시료 -> E, 이름이 MIX로 시작하는 시료 -> 검증 ΔE
"""
import argparse
import csv
import datetime

import numpy as np
import yaml

from color_model import core

NUM_KEYS = ('R_ml', 'B_ml', 'Y_ml', 'W_ml', 'A_r', 'A_g', 'A_b', 'L', 'a', 'b')


def read_samples(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            row = {'sample': r.get('sample', '')}
            for k in NUM_KEYS:
                row[k] = float(r[k]) if r.get(k) not in (None, '') else float('nan')
            rows.append(row)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description='samples.csv로 ε(E)와 A0를 맞춘다')
    ap.add_argument('--samples', required=True)
    ap.add_argument('--out', required=True)
    args = ap.parse_args(argv)

    rows = read_samples(args.samples)
    mix = [r for r in rows if r['sample'].upper().startswith('MIX')]
    fit_rows = [r for r in rows if r not in mix]

    a0 = core.fit_a0(fit_rows)
    E, r2 = core.fit_eps(fit_rows, a0)

    print('A0 =', np.round(a0, 4))
    print('E (행 R,G,B / 열 R,B,Y) =\n', np.round(E, 4))
    print('R² (R,B,Y) =', np.round(r2, 4))

    mix_de = {}
    for m in mix:
        ml = np.array([m['R_ml'], m['B_ml'], m['Y_ml'], m['W_ml']])
        c = ml[:3] / ml.sum()
        de = core.delta_e(core.predict_lab(c, a0, E), (m['L'], m['a'], m['b']))
        mix_de[m['sample']] = round(de, 2)
        print(f"{m['sample']}: 예측 ΔE = {de:.2f}")
    if mix_de:
        print('MIX 평균 ΔE =', round(float(np.mean(list(mix_de.values()))), 2))

    out = {
        'E': np.round(E, 6).tolist(),
        'a0': np.round(a0, 6).tolist(),
        'fitted_at': datetime.datetime.now().isoformat(timespec='seconds'),
        'r2': np.round(r2, 4).tolist(),
        'mix_delta_e': mix_de or None,
        'camera': None,   # TODO: inspect.yaml의 카메라 값을 같이 기록
    }
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write('# fit_eps가 만든 파일. 손으로 고치지 않는다.\n')
        yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False)
    print('저장:', args.out)


if __name__ == '__main__':
    main()
