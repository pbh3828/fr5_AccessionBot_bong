"""따르기 표 (P05 6.4). ROS를 import하지 않는 순수 모듈.

pour_table.csv 한 줄 = 실측 한 번: source_ml, angle_deg, hold_s, poured_ml
남은 양 구간마다 각도 하나, 그 각도에서 시간을 바꿔 가며 잰다.
"""
import csv
from collections import defaultdict

import numpy as np

CODE_CONFIG_MISSING = 208


class PourTable:
    def __init__(self, rows):
        """rows: (source_ml, angle_deg, hold_s, poured_ml) 목록."""
        groups = defaultdict(list)
        for s, a, h, p in rows:
            groups[float(s)].append((float(a), float(h), float(p)))
        self.levels = sorted(groups)                     # 남은 양 구간
        self.table = {}
        for s in self.levels:
            pts = sorted(groups[s], key=lambda r: r[2])  # poured 오름차순
            self.table[s] = dict(angle=float(np.median([r[0] for r in pts])),
                                 poured=np.array([r[2] for r in pts]),
                                 hold=np.array([r[1] for r in pts]))

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as f:
            rows = [(r['source_ml'], r['angle_deg'], r['hold_s'], r['poured_ml'])
                    for r in csv.DictReader(f) if r.get('source_ml')]
        return cls(rows)

    def __len__(self):
        return len(self.levels)

    def _hold_at(self, level, want_ml):
        t = self.table[level]
        if want_ml < t['poured'][0] or want_ml > t['poured'][-1]:
            return None
        return float(np.interp(want_ml, t['poured'], t['hold']))

    def lookup(self, source_ml, want_ml):
        """-> (angle_deg, hold_s, est_ml, code). 표 범위 밖이면 code 208."""
        if not self.levels or source_ml < self.levels[0] or source_ml > self.levels[-1]:
            return None, None, None, CODE_CONFIG_MISSING
        hi = next(s for s in self.levels if s >= source_ml)
        lo = max(s for s in self.levels if s <= source_ml)
        h_lo, h_hi = self._hold_at(lo, want_ml), self._hold_at(hi, want_ml)
        if h_lo is None or h_hi is None:
            return None, None, None, CODE_CONFIG_MISSING
        w = 0.0 if hi == lo else (source_ml - lo) / (hi - lo)
        hold = (1 - w) * h_lo + w * h_hi
        angle = self.table[lo if w < 0.5 else hi]['angle']   # 가까운 구간 각도
        return angle, hold, float(want_ml), 0
