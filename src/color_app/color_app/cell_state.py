"""셀 상태 표 (P05 2.6). data/cell_state.yaml에 바뀔 때마다 저장한다."""
import datetime
import os

import yaml

from color_app.codes import Code

SOURCES = ('R', 'B', 'Y', 'W')


class CellState:
    def __init__(self, path, source_full_ml=30.0, reserve_ml=5.0, mix_max_ml=40.0):
        self.path = path
        self.full = source_full_ml
        self.reserve = reserve_ml
        self.mix_max = mix_max_ml
        self.source_ml = {s: source_full_ml for s in SOURCES}
        self.mix_ml = {s: 0.0 for s in SOURCES}
        self.funnel_at = 'MIX'
        self.rod_at = 'ROD_SLOT'
        self.held = ''

    @property
    def mix_total_ml(self):
        return sum(self.mix_ml.values())

    # ------------------------------------------------ 파일
    def load(self):
        """파일이 있으면 읽는다. 없으면 기본값 그대로 저장."""
        if not os.path.exists(self.path):
            self.save()
            return self
        with open(self.path, encoding='utf-8') as f:
            d = yaml.safe_load(f) or {}
        self.source_ml.update({k: float(v) for k, v in (d.get('source_ml') or {}).items()})
        self.mix_ml.update({k: float(v) for k, v in (d.get('mix_ml') or {}).items()})
        self.funnel_at = d.get('funnel_at', self.funnel_at)
        self.rod_at = d.get('rod_at', self.rod_at)
        self.held = d.get('held', self.held) or ''
        return self

    def save(self):
        """임시 파일에 쓴 뒤 os.replace (쓰는 중에 죽어도 파일이 깨지지 않게)."""
        os.makedirs(os.path.dirname(self.path) or '.', exist_ok=True)
        d = {
            'source_ml': dict(self.source_ml),
            'mix_ml': dict(self.mix_ml),
            'funnel_at': self.funnel_at,
            'rod_at': self.rod_at,
            'held': self.held,
            'updated': datetime.datetime.now().isoformat(timespec='seconds'),
        }
        tmp = self.path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            yaml.safe_dump(d, f, allow_unicode=True, sort_keys=False)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.path)

    # ------------------------------------------------ 갱신
    def poured(self, src, ml):
        self.source_ml[src] = max(0.0, self.source_ml[src] - ml)
        self.mix_ml[src] += ml
        self.save()

    def refill(self, src):
        self.source_ml[src] = self.full
        self.save()

    def empty_mix(self):
        self.mix_ml = {s: 0.0 for s in SOURCES}
        self.save()

    def can_pour(self, add_ml):
        """add_ml: R, B, Y, W 순서 4개. -> Code.OK / LOW_SOURCE(301) / MIX_FULL(302)."""
        for s, ml in zip(SOURCES, add_ml):
            if ml > 0 and self.source_ml[s] - ml < self.reserve:
                return Code.LOW_SOURCE
        if self.mix_total_ml + sum(add_ml) > self.mix_max:
            return Code.MIX_FULL
        return Code.OK

    def low_sources(self, add_ml):
        return [s for s, ml in zip(SOURCES, add_ml) if ml > 0 and self.source_ml[s] - ml < self.reserve]

    def to_msg(self):
        from color_interfaces.msg import CellState as CellStateMsg
        return CellStateMsg(
            source_ml=[float(self.source_ml[s]) for s in SOURCES],
            mix_ml=[float(self.mix_ml[s]) for s in SOURCES],
            mix_total_ml=float(self.mix_total_ml),
            funnel_at=self.funnel_at, rod_at=self.rod_at, held=self.held)
