"""cycle - 조색 한 사이클을 이미 있는 동작들로 이어서 돌린다 (각 동작은 따로 실행).

저장소 최상위(~/fr5_AccessionBot_bong/fr5_AccessionBot_bong)에서 실행한다.

    ros2 run cm_teach_test cycle                                   # 물 놓기 → 깔때기 올리기 (기본)
    ros2 run cm_teach_test cycle --ros-args -p target:=101,134,103 -p steps:=all   # 목표 색으로 한 사이클 통째
    ros2 run cm_teach_test cycle --ros-args -p steps:=pour -p pour:="B=4"           # 파랑 4mL 만
    ros2 run cm_teach_test cycle --ros-args -p target:=101,134,103 -p dry_run:=true  # 레시피·순서만 출력
    ros2 run cm_teach_test cycle --ros-args -p target:=101,134,103 -p steps:=stir,measure,fix \
        -p poured:="Y=3.5,B=3.5"          # 중간에 멈췄을 때: 이미 MIX 에 넣은 양을 알려 주고 이어서

동작 (steps 에 쉼표로, 이 순서대로. all = water,blank,funnel,pour,funnel_off,stir,measure,fix,cap):
  water      pick_place_test       물 20mL 튜브 → MIX
  blank      color_measure --once-blank   MIX 물로 기준 잡기 (C922)
  funnel     funnel_pick           큰 깔때기 → MIX 위
  pour       pour_test             target 이 있으면 레시피 계산(color_model mix) 후 색마다, 없으면 pour 에 적은 대로
  funnel_off funnel_pick return    깔때기 → 원래 꽂이
  stir       funnel_pick (stir_points.yaml)  젓고 봉 돌려놓기
  measure    color_measure --once  색 재기 (CSV 저장)
  fix        color_model fix       목표와 차이가 크면 모자란 색을 더 붓고 (funnel→pour→funnel_off→stir→measure) 한 번 더
  cap        funnel_pick (cap_points.yaml)  초록 뚜껑을 카메라로 찾아 집어서 MIX 튜브 위에 얹기 (12-29)

튜브 남은 양: data/color/tubes.json (color_model.py tubes). 따를 때마다 자동으로 줄인다.
  새로 채웠으면: python3 src/tools/color_model.py tubes --set R=25,B=25,Y=25,W=25
처음 붓기는 레시피의 scale 배(기본 0.85)만 붓는다. 이미 넣은 색은 못 빼서 보정은 더하기만 한다.
step:=false (기본): 처음에 MOVE 한 번만. step:=true: 동작마다 MOVE, 단계마다 Enter.
color_measure 화면 창은 꺼야 한다 (카메라를 같이 못 씀). 하나라도 실패하면 거기서 멈춘다.
"""
import json
import os
import subprocess
import sys
import time

import rclpy

PKG = 'cm_teach_test'
ALL = ('water', 'blank', 'funnel', 'pour', 'funnel_off', 'stir', 'measure', 'fix', 'cap')
DYES = ('Y', 'B', 'R')            # 붓는 순서 (옅은 색부터)
MODEL = 'src/tools/color_model.py'
MEASURE = 'src/tools/color_measure.py'
STATUS = 'data/status.json'       # 대시보드가 읽는 진행 상태 (12-29)
MIN_LEFT = 3.5                     # 따르기 표 끝(90°에서 3mL 남음) + 여유
MAX_HAVE = 30.0                    # 12-30: 파랑·노랑은 30mL 로 채움 (표가 30 부터). 빨강 표는 25 부터라 25 로 채우기


class Stop(Exception):
    pass


def parse_ml(text):
    """'B=4,Y=4' 또는 'B=4:25' -> [('B', 4.0, 25.0 또는 None)]"""
    out = []
    for part in [p.strip() for p in str(text).split(',') if p.strip()]:
        try:
            src, rest = part.split('=')
            ml, have = (rest.split(':') + [None])[:2]
            out.append((src.strip().upper(), float(ml), None if have is None else float(have)))
        except ValueError:
            raise Stop(f'pour 형식이 틀렸어요: {part!r} (예: B=4 또는 B=4:25)')
    for src, ml, _ in out:
        if src not in 'WRBY' or ml <= 0:
            raise Stop(f'pour {src}={ml} 가 이상해요 (색 W/R/B/Y, mL > 0)')
    return out


class Runner:
    def __init__(self, step, speed, scale, dry):
        self.step, self.speed, self.scale, self.dry = step, speed, scale, dry
        self.now = {d: 0.0 for d in DYES}     # 이번 사이클에 MIX 에 넣은 양
        self.last = None                      # 마지막 measure 결과
        self.n = 0
        self.st = dict(state='idle', steps=[], step='', sub='', label='', pour=[], now=self.now,
                       last=None, log=[], started=time.time(), updated=time.time(), cycle_id=int(time.time()))

    # ---- 대시보드용 상태 (data/status.json) ----
    def save(self, **kw):
        if self.dry:
            return
        self.st.update(kw)
        self.st['now'] = dict(self.now)
        self.st['last'] = self.last
        self.st['updated'] = time.time()
        try:
            os.makedirs(os.path.dirname(STATUS), exist_ok=True)
            tmp = STATUS + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(self.st, f, ensure_ascii=False)
            os.replace(tmp, STATUS)
        except OSError:
            pass

    def note(self, text):
        self.st['log'] = (self.st.get('log') or [])[-40:] + [f'{time.strftime("%H:%M:%S")} {text}']
        self.save()

    # ---- 실행 도우미 ----
    def ros(self, desc, args, feed='MOVE\n'):
        sp = ['-p', f'speed:={self.speed:g}'] if self.speed else []
        if self.step:
            args = ['step:=true' if x in ('step:=false', 'confirm_grasp:=false') else x for x in args]
            feed = None
        cmd = ['ros2', 'run', PKG] + args + sp
        self.n += 1
        print(f'\n===== [{self.n}] {desc} =====\n  {" ".join(cmd[2:])}', flush=True)
        self.save(sub=desc)
        self.note(f'시작: {desc}')
        if self.dry:
            return
        r = subprocess.run(cmd, input=feed, text=True)
        if r.returncode != 0:
            raise Stop(f'{desc} 가 실패했어요 (코드 {r.returncode})')
        self.note(f'끝: {desc}')

    def py(self, desc, args, show=True):
        """python3 스크립트를 돌려 마지막 JSON 줄(또는 RESULT 줄)을 돌려준다."""
        cmd = [sys.executable] + args
        if show:
            self.n += 1
            print(f'\n===== [{self.n}] {desc} =====\n  {" ".join(args)}', flush=True)
            self.save(sub=desc)
            self.note(f'시작: {desc}')
        r = subprocess.run(cmd, capture_output=True, text=True)
        out = r.stdout.strip().splitlines()
        if show:
            for line in out:
                if not line.startswith('RESULT '):
                    print('  ' + line)
        if r.returncode != 0:
            raise Stop(f'{desc} 실패: {(r.stderr or r.stdout).strip()[-300:]}')
        for line in reversed(out):
            line = line[7:] if line.startswith('RESULT ') else line
            if line.startswith('{'):
                return json.loads(line)
        raise Stop(f'{desc}: 결과를 못 읽었어요')

    def tubes(self):
        return self.py('튜브 남은 양', [MODEL, 'tubes', '--json'], show=False)

    # ---- 동작 ----
    def water(self):
        self.ros('물 튜브 → MIX', ['pick_place_test', '--ros-args', '-p', 'step:=false'], 'MOVE\n\n')

    def blank(self):
        if self.dry:
            print(f'\n===== 기준(물) 잡기 =====\n  {MEASURE} --once-blank')
            return
        r = self.py('기준(물) 잡기', [MEASURE, '--once-blank'])
        if not r.get('ok'):
            raise Stop(r.get('error', '기준을 못 잡았어요'))

    def funnel(self):
        self.ros('깔때기 → MIX', ['funnel_pick', '--ros-args', '-p', 'step:=false', '-p', 'confirm_grasp:=false'])

    def funnel_off(self):
        self.ros('깔때기 → 꽂이', ['funnel_pick', '--ros-args', '-p', 'mode:=return',
                                  '-p', 'step:=false', '-p', 'confirm_grasp:=false'])

    def stir(self):
        self.ros('젓기', ['funnel_pick', '--ros-args', '-p', 'points_file:=src/cm_teach_test/config/stir_points.yaml',
                         '-p', 'step:=false', '-p', 'confirm_grasp:=false'])

    def cap(self):
        self.ros('뚜껑 얹기', ['funnel_pick', '--ros-args', '-p', 'points_file:=src/cm_teach_test/config/cap_points.yaml',
                            '-p', 'step:=false', '-p', 'confirm_grasp:=false'])

    def pour_list(self, items):
        """items: [(색, mL, have 또는 None)]. 튜브 양 확인 → 따르기 → 남은 양 줄이기."""
        t = self.tubes()
        for src, ml, have in items:
            if ml <= 0:
                continue
            h = have if have is not None else t.get(src)
            if h is None:
                raise Stop(f'{src} 튜브 양을 몰라요: python3 {MODEL} tubes --set {src}=25')
            if h > MAX_HAVE + 0.01:
                raise Stop(f'{src} 튜브 {h:g}mL 는 따르기 표(최대 {MAX_HAVE:g}mL)보다 많아요')
            if h - ml < MIN_LEFT:
                raise Stop(f'{src} 튜브에 {h:g}mL 라 {ml:g}mL 를 못 따라요 (최소 {MIN_LEFT:g}mL 남아야 함). 채우고 tubes --set')
            self.ros(f'따르기 {src} {ml:g}mL (튜브 {h:g} → {h - ml:g}mL)',
                     ['pour_test', '--ros-args', '-p', 'step:=false', '-p', f'src:={src}',
                      '-p', f'ml:={ml:g}', '-p', f'have:={h:g}'])
            if not self.dry:
                # have 를 직접 적었으면(:25) 그 값에서 뺀 양을 그대로 기록 (12-29: 안 그러면 기록이 마이너스로 감)
                arg = ['--set', f'{src}={h - ml:g}'] if have is not None else ['--use', f'{src}={ml:g}']
                t = self.py('', [MODEL, 'tubes'] + arg + ['--json'], show=False)
            else:
                t[src] = h - ml
            if src in self.now:
                self.now[src] += ml

    def recipe(self, target):
        r = self.py(f'레시피 계산 (목표 RGB {target})',
                    [MODEL, 'mix', f'--target={target}', '--json', '--min-ml', '2', '--scale', f'{self.scale:g}'])
        print(f'  전부: {r["full_ml"]}  → 처음 붓기({self.scale:g}배): {r["ml"]}  예상 RGB {r["pred_rgb"]}')
        return [(d, float(r['ml'].get(d, 0)), None) for d in DYES]

    def measure(self, label):
        if self.dry:
            print(f'\n===== 색 재기 =====\n  {MEASURE} --once {label}')
            return
        r = self.py('색 재기', [MEASURE, '--once', label])
        if not r.get('ok'):
            raise Stop(r.get('error', '색을 못 쟀어요'))
        self.last = r
        self.note(f'색: RGB {r["rgb"]}  A {r["A"]}')
        return r

    def fix(self, target, label):
        if self.dry:
            print('\n===== 보정 판단 (measure 결과로) =====')
            return
        if not target or self.last is None:
            raise Stop('fix 는 target 과 measure 가 먼저 있어야 해요')
        now = ','.join(f'{d}={v:g}' for d, v in self.now.items())
        A = ','.join(f'{v:g}' for v in self.last['A'])
        r = self.py('보정 판단', [MODEL, 'fix', f'--target={target}', f'--measured-a={A}', f'--now={now}',
                                 '--min-ml', '2', '--json'])
        add = {d: float(v) for d, v in r['add_ml'].items() if float(v) > 0}
        print(f'  지금 오차 {r["error_now"]:.3f} → 더 부으면 {r["error_after"]:.3f}   더 부을 양 {add or "없음"}')
        if not r['need']:
            print('  목표에 충분히 가까워요. 보정 안 함')
            return
        self.funnel()
        self.pour_list([(d, add[d], None) for d in DYES if d in add])
        self.funnel_off()
        self.stir()
        self.measure(label + '_fix')


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('cycle')
    for k, v in (('steps', 'water,funnel'), ('pour', ''), ('target', ''), ('label', ''), ('speed', 0.0),
                 ('scale', 0.85), ('dry_run', False), ('step', False), ('poured', '')):
        node.declare_parameter(k, v)
    P = lambda k: node.get_parameter(k).value  # noqa: E731
    steps_txt = str(P('steps')).strip()
    steps = list(ALL) if steps_txt == 'all' else [s.strip() for s in steps_txt.split(',') if s.strip()]
    target = str(P('target')).replace(' ', '')
    pour_txt, speed, scale = str(P('pour')), float(P('speed') or 0), float(P('scale'))
    dry, step = bool(P('dry_run')), bool(P('step'))
    poured_txt = str(P('poured'))
    label = str(P('label')) or ('T' + target.replace(',', '_') if target else 'cycle')
    node.destroy_node()
    rclpy.shutdown()

    code = 0
    try:
        bad = [s for s in steps if s not in ALL]
        if bad:
            raise Stop(f'모르는 동작 {bad} (가능: {", ".join(ALL)}, 또는 all)')
        if speed and not 0 < speed <= 30:
            raise Stop('speed 는 30% 이하')
        if not 0.5 <= scale <= 1.0:
            raise Stop('scale 은 0.5~1.0')
        if not os.path.exists(MODEL) or not os.path.exists(MEASURE):
            raise Stop('저장소 최상위 폴더에서 실행하세요 (src/tools 가 안 보여요)')
        if 'pour' in steps and not target and not pour_txt:
            raise Stop('pour 를 하려면 -p target:=R,G,B 또는 -p pour:="B=4" 를 주세요')
        if 'fix' in steps and not target:
            raise Stop('fix 는 target 이 필요해요')

        run = Runner(step, speed, scale, dry)
        for src, ml, _ in parse_ml(poured_txt):
            if src in run.now:
                run.now[src] += ml
        if poured_txt:
            print('이미 넣은 양: ' + ', '.join(f'{d} {v:g}mL' for d, v in run.now.items()))
        # pour 를 적었으면 그대로 붓고 target 은 fix 비교에만 씀 (대시보드 색상환에서 고른 색)
        items = parse_ml(pour_txt) if pour_txt else (run.recipe(target) if ('pour' in steps and target) else [])
        print('\n이어서 돌릴 동작: ' + ' → '.join(steps))
        if 'pour' in steps:
            print('붓기: ' + (', '.join(f'{s} {m:g}mL' for s, m, _ in items if m > 0) or '없음'))
            print('튜브 남은 양: ' + json.dumps(run.tubes()))
        if not dry:
            print('\ncolor_measure 화면 창을 껐는지, MIX·꽂이 자리, 튜브·깔때기 위치, E-STOP 을 확인하세요.')
            if step:
                print('단계 모드: 동작마다 MOVE 를 입력하고, 단계마다 Enter 를 누르세요.')
            elif input('한 번에 움직이려면 MOVE 입력: ').strip() != 'MOVE':
                print('취소했어요.')
                return
        run.save(state='running', steps=steps, label=label, target=target,
                 pour=[dict(src=s_, ml=m_, have=h_) for s_, m_, h_ in items], step='')
        for s in steps:
            run.save(step=s, sub='')
            if s == 'pour':
                run.pour_list(items)
            elif s == 'measure':
                run.measure(label)
            elif s == 'fix':
                run.fix(target, label)
            else:
                getattr(run, s)()
        print('\n사이클을 모두 끝냈어요.')
        run.save(state='done', step='', sub='')
        run.note('사이클 끝')
        if run.last:
            print(f'마지막 색: RGB {run.last["rgb"]}  A {run.last["A"]}' + (f'  (목표 RGB {target})' if target else ''))
        print('넣은 양: ' + ', '.join(f'{d} {v:g}mL' for d, v in run.now.items()))
    except Stop as e:
        print('\n멈춤:', e)
        code = 1
        if 'run' in locals():
            run.save(state='failed', error=str(e))
            run.note(f'멈춤: {e}')
    except KeyboardInterrupt:
        print('\nCtrl+C: 사이클을 멈춰요')
        code = 1
        if 'run' in locals():
            run.save(state='failed', error='Ctrl+C')
    raise SystemExit(code)


if __name__ == '__main__':
    main(sys.argv)
