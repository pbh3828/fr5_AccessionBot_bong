"""디지털 트윈 물건 추적 (12-29). 서버에서 0.2초마다 돈다 (브라우저를 안 켜도 기록됨).

잡았다/놓았다 판단은 '그리퍼 실제 위치'로 한다 (cmd_server GetGripperCurPosition):
  열려 있다가 닫히고 멈추면 → 손가락 근처(30mm)의 물건을 찾음
     간격이 empty_below_mm 이하  → 빈손 (안 잡힘, 물건 그대로)
     간격이 그 물건 폭 범위 안    → 잡음 ✓ (손을 따라감)
     범위 밖                      → 잡음 ? (따라가지만 경고)
  잡은 채로 다시 열리면 → 그 자리에 놓음 (가까운 자리 25mm 안이면 거기에 딱 맞춤)
근처에 물건이 없으면 지금 cycle 단계의 물건이 120mm 안에 있을 때만 잡은 것으로 본다
(뚜껑처럼 카메라로 찾아서 자리가 바뀐 경우). 그리퍼를 못 읽으면 cycle 단계로만 자리를 정한다.
위치는 모두 mm, 자세는 4x4 (행 우선). 상태는 data/twin_state.json 에 남는다.
"""
import json
import math
import os
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
STATE_FILE = 'data/twin_state.json'

DEFAULT_CFG = {
    'open_pct': 90,            # 이 % 이상이면 열림
    'release_rise_pct': 6,     # 잡은 % 보다 이만큼 더 열리면 놓음
    'settle_s': 0.5,           # 닫힌 뒤 이 시간 동안 안 움직이면 멈춘 것
    'empty_below_mm': 4.0,     # 이 간격 이하면 빈손 (끝까지 닫힘)
    'near_mm': 30.0,           # 손가락 ↔ 물건 잡는 점
    'step_near_mm': 120.0,     # 근처에 없을 때 지금 단계 물건을 인정하는 거리
    'snap_mm': 25.0,           # 놓을 때 자리에 맞추는 거리
    'pct_to_mm': [[0, 1.09], [100, 41.79]],    # DH PGEA-100-40 (fr5_bootcamp gripper.yaml)
    'width_mm': {'tube': [26, 32], 'funnel': [4, 16], 'rod': [25, 33], 'cap': [27, 34]},
    # 프로그램이 닫으라고 보내는 % (yaml 의 gripper.grasp). 빈손이면 딱 이 % 에서 멈추고,
    # 물건이 있으면 물건에 걸려서 이보다 더 열린 % 에서 멈춘다 → 차이가 이 tol 보다 작으면 빈손
    'grasp_pct': {'tube': 65, 'funnel': 20, 'rod': 70, 'cap': 67},
    'grasp_tol_pct': 1.5,
    # 물건 폭이 명령 간격과 거의 같아서 빈손과 구분이 안 되는 것 (잡아도 '잡음 ?' 로 표시)
    'no_empty_check': ['rod', 'funnel'],
}
STEP_OBJ = {'water': ['tube_W'], 'pour': ['tube_R', 'tube_B', 'tube_Y'], 'fix': ['tube_R', 'tube_B', 'tube_Y', 'funnel', 'rod'],
            'funnel': ['funnel'], 'funnel_off': ['funnel'], 'stir': ['rod'], 'cap': ['cap']}


# ------------------------------------------------------------ 4x4 (mm)

def rot(rx, ry, rz):
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
            [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
            [-sb, cb * sa, cb * ca]]


def pose_mat(tcp):
    R = rot(*tcp[3:6])
    return [R[0] + [tcp[0]], R[1] + [tcp[1]], R[2] + [tcp[2]], [0, 0, 0, 1]]


def trans(p):
    return [[1, 0, 0, p[0]], [0, 1, 0, p[1]], [0, 0, 1, p[2]], [0, 0, 0, 1]]


def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inv(M):
    R = [[M[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(R[i][k] * M[k][3] for k in range(3)) for i in range(3)]
    return [R[0] + [t[0]], R[1] + [t[1]], R[2] + [t[2]], [0, 0, 0, 1]]


def pos(M):
    return [M[0][3], M[1][3], M[2][3]]


def dist(a, b):
    return math.dist(a, b)


def along(tcp, mm):
    R = rot(*tcp[3:6])
    return [tcp[0] + R[0][2] * mm, tcp[1] + R[1][2] * mm, tcp[2] + R[2][2] * mm]


def upright_at(p):
    return trans(p)


# ------------------------------------------------------------ 추적

class Twin:
    def __init__(self, scene):
        self.cfg = dict(DEFAULT_CFG)
        try:
            with open(os.path.join(HERE, 'twin.yaml'), encoding='utf-8') as f:
                self.cfg.update(yaml.safe_load(f) or {})
        except OSError:
            pass
        self.objs = {}
        for src, t in scene.get('tubes', {}).items():
            rests = [dict(name='slot', p=t['grip'])]
            if src == 'W' and scene.get('mix'):
                rests.append(dict(name='mix', p=scene['mix']['grip']))
            self.objs[f'tube_{src}'] = dict(kind='tube', grip_mm=148.0, rests=rests)
        for k, o in scene.get('objects', {}).items():
            rests = [dict(name='home', p=o['home']), dict(name='dest', p=o['dest'])]
            self.objs[k] = dict(kind=k, grip_mm=155.0, rests=rests)
        for o in self.objs.values():
            o.update(pose=upright_at(o['rests'][0]['p']), at=o['rests'][0]['name'], held=False, rel=None, check='')
        self.grip = dict(pct=None, width=None, state='?', msg='', ok=None, held=None, t=0)
        self._hist = []          # (t, pct)
        self._closed_done = False
        self._held_pct = None
        self.events = []
        self._cycle = None
        # 12-30: 서버를 켜면 늘 처음 자리(물 튜브는 노랑 옆 칸, MIX 칸은 비어 있음)에서 시작
        self.reset()

    # ----- 저장
    def save(self):
        data = {k: dict(pose=o['pose'], at=o['at'], held=o['held'], rel=o['rel'], check=o['check'])
                for k, o in self.objs.items()}
        try:
            os.makedirs(os.path.dirname(STATE_FILE), exist_ok=True)
            with open(STATE_FILE + '.tmp', 'w') as f:
                json.dump(dict(objs=data, time=time.time()), f)
            os.replace(STATE_FILE + '.tmp', STATE_FILE)
        except OSError:
            pass

    def load(self):
        try:
            with open(STATE_FILE) as f:
                data = json.load(f).get('objs', {})
        except (OSError, ValueError):
            return
        for k, d in data.items():
            if k in self.objs:
                self.objs[k].update(pose=d['pose'], at=d.get('at'), held=d.get('held', False),
                                    rel=d.get('rel'), check=d.get('check', ''))

    def reset(self):
        for o in self.objs.values():
            o.update(pose=upright_at(o['rests'][0]['p']), at=o['rests'][0]['name'], held=False, rel=None, check='')
        self._held_pct = None
        self.note('자리 처음으로')
        self.save()

    def note(self, msg):
        self.grip['msg'] = msg
        self.events = (self.events + [time.strftime('%H:%M:%S ') + msg])[-20:]

    # ----- 판단
    def width(self, pct):
        tbl = self.cfg['pct_to_mm']
        (p0, w0), (p1, w1) = tbl[0], tbl[-1]
        return w0 + (w1 - w0) * (pct - p0) / (p1 - p0)

    def held_key(self):
        for k, o in self.objs.items():
            if o['held']:
                return k
        return None

    def finger(self, tcp, o):
        return along(tcp, o['grip_mm'])

    def grab(self, tcp, pct, step):
        T = pose_mat(tcp)
        w = self.width(pct)
        best, bd = None, 1e9
        for k, o in self.objs.items():
            d = dist(self.finger(tcp, o), pos(o['pose']))
            if d < bd:
                best, bd = k, d
        cand = best if bd <= self.cfg['near_mm'] else None
        moved = False
        if cand is None:   # 근처에 없음 → 지금 단계 물건이면 인정 (뚜껑처럼 위치가 바뀐 것)
            for k in STEP_OBJ.get(step or '', []):
                o = self.objs.get(k)
                if o and dist(self.finger(tcp, o), pos(o['pose'])) <= self.cfg['step_near_mm']:
                    cand, moved = k, True
                    break
        if w <= self.cfg['empty_below_mm']:
            if cand:
                self.grip.update(ok=False, held=None)
                self.note(f'빈손: 그리퍼가 끝까지 닫힘 ({w:.1f}mm) · {cand} 안 잡힘')
            else:   # 프로그램 시작할 때 ActGripper(초기화)도 끝까지 닫혔다 열림 → 경고 아님
                self.grip.update(ok=None, held=None)
                self.note(f'그리퍼 닫힘 {w:.1f}mm · 근처에 물건 없음 (초기화일 수 있음)')
            return
        if cand is None:
            self.grip.update(ok=None, held=None)
            self.note(f'닫힘 {w:.1f}mm · 근처에 아는 물건 없음 (가장 가까운 {best} {bd:.0f}mm)')
            return
        o = self.objs[cand]
        cmd = self.cfg['grasp_pct'].get(o['kind'])
        unsure = o['kind'] in self.cfg['no_empty_check']
        if cmd is not None and not unsure and abs(pct - cmd) < self.cfg['grasp_tol_pct']:
            self.grip.update(ok=False, held=None)
            self.note(f'빈손 같아요: 명령한 {cmd}% 까지 닫힘 ({pct:.1f}%) · {cand} 안 잡힘')
            return
        if moved:   # 손가락 위치로 옮겨서 잡음
            o['pose'] = upright_at(self.finger(tcp, o))
        lo, hi = self.cfg['width_mm'].get(o['kind'], [0, 99])
        ok = lo <= w <= hi and not unsure
        o.update(held=True, rel=mul(inv(T), o['pose']), check='ok' if ok else 'warn', at=None)
        self._held_pct = pct
        self.grip.update(ok=ok, held=cand)
        self.note(f'{"잡음 ✓" if ok else ("잡음 ? (빈손과 구분 안 됨)" if unsure else "잡음 ? (폭이 예상과 다름)")} {cand} · 간격 {w:.1f}mm (예상 {lo}~{hi})')
        self.save()

    def release(self, k, w):
        o = self.objs[k]
        p = pos(o['pose'])
        snap = min(o['rests'], key=lambda r: dist(r['p'], p))
        if dist(snap['p'], p) <= self.cfg['snap_mm']:
            o.update(pose=upright_at(snap['p']), at=snap['name'])
            where = snap['name']
        else:
            o.update(pose=upright_at(p), at=None)
            where = f'{p[0]:.0f},{p[1]:.0f},{p[2]:.0f}'
        o.update(held=False, rel=None, check='')
        self._held_pct = None
        self.grip.update(held=None, ok=None)
        self.note(f'놓음 {k} → {where} (간격 {w:.1f}mm)')
        self.save()

    def update(self, tcp, pct, status):
        now = time.time()
        st_ = status or {}
        # 새 사이클이 시작되면 (물 튜브를 옮기기 전) 처음 자리로
        if st_.get('state') == 'running' and st_.get('cycle_id') != self._cycle:
            first = self._cycle is None
            self._cycle = st_.get('cycle_id')
            if not first and not self.held_key() and (st_.get('steps') or [''])[0] == 'water' and st_.get('step') == 'water':
                self.reset()
        elif st_.get('state') != 'running' and self._cycle is None:
            self._cycle = st_.get('cycle_id')
        step = (status or {}).get('step') if (status or {}).get('state') == 'running' else None
        if pct is None:
            self.grip.update(pct=None, width=None, state='?')
            self._fallback(status)
            return
        w = self.width(pct)
        self.grip.update(pct=round(pct, 1), width=round(w, 1), t=now)
        self._hist = [(t, p) for t, p in self._hist if now - t < 3.0] + [(now, pct)]
        recent = [p for t, p in self._hist if now - t <= self.cfg['settle_s']]
        settled = len(recent) >= 2 and max(recent) - min(recent) < 0.6 and now - self._hist[0][0] >= self.cfg['settle_s']
        is_open = pct >= self.cfg['open_pct']
        self.grip['state'] = '열림' if is_open else ('닫힘' if settled else '움직이는 중')
        hk = self.held_key()
        if hk:
            o = self.objs[hk]
            if tcp:
                o['pose'] = mul(pose_mat(tcp), o['rel'])
            if is_open or (self._held_pct is not None and pct >= self._held_pct + self.cfg['release_rise_pct']):
                self.release(hk, w)
                self._closed_done = not is_open
            return
        if is_open:
            self._closed_done = False
            return
        if settled and not self._closed_done and tcp:
            self._closed_done = True
            self.grab(tcp, pct, step)

    def _fallback(self, st):
        """그리퍼를 못 읽을 때: cycle 단계로 자리만 정함 (따라가지는 않음)."""
        st = st or {}
        steps = st.get('steps') or []
        if st.get('state') == 'done':
            done = set(steps)
        else:
            i = steps.index(st['step']) if st.get('step') in steps else -1
            done = set(steps[:i]) if i >= 0 else set()

        def put(k, name):
            o = self.objs.get(k)
            if o:
                r = next((x for x in o['rests'] if x['name'] == name), o['rests'][0])
                o.update(pose=upright_at(r['p']), at=r['name'], held=False, rel=None)
        put('tube_W', 'mix' if 'water' in done else 'slot')
        for k in ('tube_R', 'tube_B', 'tube_Y', 'rod'):
            put(k, 'slot' if k.startswith('tube') else 'home')
        put('funnel', 'dest' if 'funnel' in done and 'funnel_off' not in done else 'home')
        put('cap', 'dest' if 'cap' in done else 'home')

    def snapshot(self):
        return dict(objects={k: dict(kind=o['kind'], pose=o['pose'], held=o['held'], at=o['at'], check=o['check'])
                             for k, o in self.objs.items()},
                    grip=dict(self.grip), events=self.events[-8:])
