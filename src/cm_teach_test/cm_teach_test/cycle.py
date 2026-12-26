"""cycle - 조색 한 사이클을 이미 있는 동작들로 이어서 돌린다 (각 동작은 따로 ros2 run 으로 실행).

    ros2 run cm_teach_test cycle                                  # 물 놓기 → 깔때기 올리기 (기본)
    ros2 run cm_teach_test cycle --ros-args -p steps:=water,funnel,pour,funnel_off,stir \
        -p pour:="B=4:25,Y=4:25"                                  # 따를 색=mL:지금 튜브 양
    ros2 run cm_teach_test cycle --ros-args -p dry_run:=true      # 무엇을 돌릴지만 출력
    ros2 run cm_teach_test cycle --ros-args -p step:=true         # 단계마다 Enter (동작마다 MOVE 도 직접)

동작 (steps 에 쉼표로, 이 순서대로):
  water      pick_place_test  물 20mL 튜브 → MIX
  funnel     funnel_pick      큰 깔때기 → MIX 위
  pour       pour_test        pour 에 적은 색마다 (src, ml, have)
  funnel_off funnel_pick mode:=return  깔때기 → 원래 꽂이
  stir       funnel_pick (stir_points.yaml)  젓고 봉 돌려놓기

step:=false (기본): 처음에 MOVE 한 번만. 각 동작은 단계 확인 없이 쭉 간다.
step:=true: 각 동작이 평소처럼 MOVE 를 묻고 단계마다 Enter 를 기다린다.
하나라도 실패하면 거기서 멈춘다.
Ctrl+C 는 지금 돌고 있는 동작에 전달되어 로봇을 멈춘다.
"""
import subprocess
import sys

import rclpy

PKG = 'cm_teach_test'
ALL = ('water', 'funnel', 'pour', 'funnel_off', 'stir')


def parse_pour(text):
    """'B=4:25,Y=4:25' -> [('B', 4.0, 25.0), ('Y', 4.0, 25.0)]"""
    out = []
    for part in [p.strip() for p in str(text).split(',') if p.strip()]:
        try:
            src, rest = part.split('=')
            ml, have = rest.split(':')
            out.append((src.strip().upper(), float(ml), float(have)))
        except ValueError:
            raise ValueError(f'pour 형식이 틀렸어요: {part!r} (예: B=4:25 = 파랑 4mL, 튜브에 25mL)')
    for src, ml, have in out:
        if src not in 'WRBY' or not 0 < ml < have:
            raise ValueError(f'pour {src}={ml}:{have} 가 이상해요 (색 W/R/B/Y, 0 < mL < 튜브 양)')
    return out


def build(steps, pour, speed, step=False):
    """-> [(설명, 명령 리스트, 표준입력 문자열 또는 None=터미널에서 직접)]"""
    sp = ['-p', f'speed:={speed:g}'] if speed else []
    jobs = []
    for s in steps:
        if s == 'water':
            jobs.append(('물 튜브 → MIX', ['ros2', 'run', PKG, 'pick_place_test', '--ros-args',
                                          '-p', 'step:=false'] + sp, 'MOVE\n\n'))
        elif s == 'funnel':
            jobs.append(('깔때기 → MIX', ['ros2', 'run', PKG, 'funnel_pick', '--ros-args',
                                         '-p', 'step:=false', '-p', 'confirm_grasp:=false'] + sp, 'MOVE\n'))
        elif s == 'pour':
            if not pour:
                raise ValueError('steps 에 pour 가 있으면 -p pour:="B=4:25" 처럼 적어 주세요')
            for src, ml, have in pour:
                jobs.append((f'따르기 {src} {ml:g}mL (튜브 {have:g}mL)',
                             ['ros2', 'run', PKG, 'pour_test', '--ros-args', '-p', 'step:=false',
                              '-p', f'src:={src}', '-p', f'ml:={ml:g}', '-p', f'have:={have:g}'] + sp,
                             'MOVE\n'))
        elif s == 'funnel_off':
            jobs.append(('깔때기 → 꽂이', ['ros2', 'run', PKG, 'funnel_pick', '--ros-args', '-p', 'mode:=return',
                                          '-p', 'step:=false', '-p', 'confirm_grasp:=false'] + sp, 'MOVE\n'))
        elif s == 'stir':
            jobs.append(('젓기', ['ros2', 'run', PKG, 'funnel_pick', '--ros-args',
                                 '-p', 'points_file:=src/cm_teach_test/config/stir_points.yaml',
                                 '-p', 'step:=false', '-p', 'confirm_grasp:=false'] + sp, 'MOVE\n'))
        else:
            raise ValueError(f'모르는 동작 {s!r} (가능: {", ".join(ALL)})')
    if step:   # 단계마다 Enter: 자식 프로그램이 터미널에서 직접 묻는다
        jobs = [(d, [x if x not in ('step:=false', 'confirm_grasp:=false') else 'step:=true' for x in cmd], None)
                for d, cmd, _ in jobs]
    return jobs


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('cycle')
    for k, v in (('steps', 'water,funnel'), ('pour', ''), ('speed', 0.0), ('dry_run', False), ('step', False)):
        node.declare_parameter(k, v)
    P = lambda k: node.get_parameter(k).value  # noqa: E731
    steps = [s.strip() for s in str(P('steps')).split(',') if s.strip()]
    pour_text, speed, dry = str(P('pour')), float(P('speed') or 0), bool(P('dry_run'))
    step = bool(P('step'))
    node.destroy_node()
    rclpy.shutdown()

    try:
        if speed and not 0 < speed <= 30:
            raise ValueError('speed 는 30% 이하')
        jobs = build(steps, parse_pour(pour_text), speed, step)
    except ValueError as e:
        print('멈춤:', e)
        raise SystemExit(1)

    print('이어서 돌릴 동작:')
    for i, (desc, cmd, _) in enumerate(jobs, 1):
        print(f'  {i}. {desc:24s} {" ".join(cmd[2:])}')
    if dry:
        return
    print('\n저장소 최상위에서 실행했는지, MIX·꽂이 자리, 튜브·깔때기 위치, E-STOP 을 확인하세요.')
    if step:
        print('단계 모드: 동작마다 MOVE 를 입력하고, 단계마다 Enter 를 누르세요.')
    elif input('한 번에 움직이려면 MOVE 입력: ').strip() != 'MOVE':
        print('취소했어요.')
        return
    for i, (desc, cmd, feed) in enumerate(jobs, 1):
        print(f'\n===== [{i}/{len(jobs)}] {desc} =====', flush=True)
        try:
            r = subprocess.run(cmd, input=feed, text=True)
        except KeyboardInterrupt:
            print('\nCtrl+C: 사이클을 멈춰요')
            raise SystemExit(1)
        if r.returncode != 0:
            print(f'\n[{i}/{len(jobs)}] {desc} 가 실패했어요 (코드 {r.returncode}). 여기서 멈춰요.')
            raise SystemExit(r.returncode)
    print('\n사이클을 모두 끝냈어요.')


if __name__ == '__main__':
    main(sys.argv)
