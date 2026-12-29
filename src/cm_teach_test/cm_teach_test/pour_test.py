"""pour_test - 물 튜브를 집어 깔때기에 각도만큼 기울여 따르고, 원래 칸에 돌려놓는다.

    ros2 run cm_teach_test pour_test --ros-args -p dry_run:=true              # 계산한 자세만 출력
    ros2 run cm_teach_test pour_test --ros-args -p angle:=90 -p wait:=4       # 한 단계씩 (Enter)
    ros2 run cm_teach_test pour_test --ros-args -p angle:=90 -p wait:=4 -p step:=false
    ros2 run cm_teach_test pour_test --ros-args -p ml:=3 -p have:=22 -p step:=false  # 양으로 (각도 자동)
    ros2 run cm_teach_test pour_test --ros-args -p src:=B -p ml:=4 -p have:=25       # 파랑 튜브에서

src: 어느 튜브를 집을지. W 물(기본) · R 빨강 · B 파랑 · Y 노랑.
     yaml 의 sources 에 점 이름 앞부분이 있다 (W → CM_PICK_SAFE/PRE/GRASP/LIFT, R → CM_R_SAFE ...).
     아래 순서의 CM_PICK_* 는 고른 튜브의 점으로 바뀐다.

순서:
  열기 → MoveJ CM_PICK_SAFE → MoveL CM_PICK_PRE → MoveL CM_PICK_GRASP → 잡기
  → MoveL CM_PICK_LIFT → MoveJ CM3_POUR_LIFT (깔때기 위, 세운 튜브)
  → MoveL 시작점 위(start_deg, +approach_mm) → MoveL 시작점 (입구가 따르는 자리, start_deg)
  → 입구를 축으로 step_deg 씩 angle 까지 기울이기 → wait 초 기다리기
  → 다시 start_deg 까지 세우기 → drip_s 기다리기 → 시작점 위 → CM3_POUR_LIFT
  → MoveJ CM_PICK_LIFT → MoveL CM_PICK_GRASP → 열기 → MoveL CM_PICK_PRE → MoveL CM_PICK_SAFE

따르는 자세는 찍은 CM3_POUR_TILT 의 튜브 입구를 축으로 계산한다 (pour_geom).
파라미터: angle(목표 각도, 0=세움 90=수평), ml·have(따를 양·지금 튜브 양 mL, 주면 각도를 pour_table 에서 찾음), wait(초), speed(이동 %, 최대 30),
         tilt_speed(기울이기 %, 최대 30), step, dry_run, points_file, grip_settle_s
"""
import math
import os
import threading
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import MultiThreadedExecutor

from cm_teach_test import cmd_io as c
from cm_teach_test import pour_geom as pg
from cm_teach_test import teach_file

DEFAULT_FILE = 'src/cm_teach_test/config/pour_points.yaml'
MAX_SPEED = 30.0
ID_UP, ID_START, ID_TILT0 = 6, 7, 8      # CART 번호 (1~5 는 고정 점)
KINDS = ('SAFE', 'PRE', 'GRASP', 'LIFT')
DEFAULT_SOURCES = {'W': {'points': 'CM_PICK', 'name': '물'}}


class Stop(Exception):
    pass


def fmt(p):
    return '(' + ', '.join(f'{v:.1f}' for v in p[:3]) + ' | ' + \
        ', '.join(f'{v:.1f}' for v in p[3:]) + ')'


def pick_names(data, src):
    """src(W/R/B/Y) -> ({'SAFE': 'CM_R_SAFE', ...}, 이름)."""
    sources = data.get('sources') or DEFAULT_SOURCES
    s = sources.get(str(src).upper())
    if not s:
        raise Stop(f'src {src!r} 가 yaml 의 sources 에 없어요 (가능: {", ".join(sources)})')
    return {k: f'{s["points"]}_{k}' for k in KINDS}, s.get('name', src)


def plan(data, angle, src='W'):
    """실행에 쓸 자세들을 계산한다 (로봇 없이). -> dict"""
    pts = data['points']
    N, _ = pick_names(data, src)
    for n in list(N.values()) + ['CM3_POUR_LIFT', 'CM3_POUR_TILT']:
        p = pts.get(n) or {}
        if p.get('tcp') is None or p.get('joints_deg') is None:
            raise Stop(f'{n} 점이 없어요 (yaml 의 points). record_points 로 찍으세요')
    pr = data.get('pour') or {}
    grip_mm = float(pr.get('grip_mm', 148))
    mouth_mm = float(pr.get('mouth_mm', 20))
    a0 = float(pr.get('start_deg', 45))
    step = float(pr.get('step_deg', 5))
    amax = float(pr.get('max_deg', 130))
    up_mm = float(pr.get('approach_mm', 50))
    if not a0 < angle <= amax:
        raise Stop(f'angle {angle}° 는 안 돼요 ({a0} < angle <= {amax})')
    up = pg.tube_up_in_tool(pts[N['GRASP']]['tcp'])
    tilt = pts['CM3_POUR_TILT']['tcp']
    start = pg.pour_pose(tilt, up, a0, grip_mm, mouth_mm)
    start_up = list(start)
    start_up[2] += up_mm
    angles = pg.angle_steps(a0, angle, step)
    poses = [pg.pour_pose(tilt, up, a, grip_mm, mouth_mm) for a in angles]
    mouth = pg.mouth_world(tilt, up, grip_mm, mouth_mm)
    lift_tcp = pts['CM3_POUR_LIFT']['tcp']
    for name, a, b in (('POUR_LIFT→시작점 위', lift_tcp, start_up), ('시작점 위→시작점', start_up, start)):
        d = math.dist(a[:3], b[:3])
        if d > data.get('max_linear_mm', 250):
            raise Stop(f'{name} 직선 {d:.0f}mm 가 너무 길어요')
    return dict(N=N, up=up, start=start, start_up=start_up, angles=angles, poses=poses,
                mouth=mouth, a0=a0, lift_angle=pg.tube_angle_deg(lift_tcp, up))


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('pour_test')
    for k, v in (('angle', 90.0), ('ml', 0.0), ('have', 0.0), ('wait', 4.0), ('speed', 0.0), ('tilt_speed', 0.0),
                 ('step', True), ('dry_run', False), ('points_file', ''), ('src', 'W'),
                 ('grip_settle_s', 1.5), ('drip_s', 1.0)):
        # angle:=90 처럼 정수로 줘도 되게 (ROS 는 90 을 INTEGER 로 읽어서 DOUBLE 과 충돌)
        node.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
    P = lambda k: node.get_parameter(k).value  # noqa: E731
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    code = 0
    io = None
    try:
        path = P('points_file') or DEFAULT_FILE
        if not os.path.exists(path):                     # 저장소 최상위가 아니면 설치된 share
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('cm_teach_test'),
                                'config', 'pour_points.yaml')
        data = teach_file.load(path)
        pts = data['points']
        speed = float(P('speed') or data.get('speed_pct', 10))
        tspeed = float(P('tilt_speed') or (data.get('pour') or {}).get('tilt_speed_pct', speed))
        angle, wait = float(P('angle')), float(P('wait'))
        ml, have = float(P('ml')), float(P('have'))
        src = P('src')
        if isinstance(src, bool):      # ROS 가 'Y' 를 true(불리언)로 읽는다 (YAML 1.1). 12-28
            src = 'Y' if src else 'N'
        src = str(src).upper()
        # 칸마다 따르기 표가 다를 수 있다 (12-28 파랑 칸은 물 칸보다 덜 나옴): sources.<색>.pour_table 이 우선
        src_cfg = (data.get('sources') or {}).get(src) or {}
        table = src_cfg.get('pour_table') or data.get('pour_table')
        table_name = f'sources.{src}.pour_table' if src_cfg.get('pour_table') else 'pour_table'
        if ml > 0:
            if have <= 0:
                raise Stop('ml 을 쓰려면 지금 튜브 양 have(mL)도 주세요. 예: -p ml:=3 -p have:=22')
            try:
                angle = round(pg.angle_for_volume(table, have, ml), 1)
            except (KeyError, ValueError) as e:
                raise Stop(f'각도를 못 정했어요: {e}')
            print(f'{have:g}mL 에서 {ml:g}mL 따르기 → {angle:.1f}° (남을 양 {have - ml:g}mL, 표 {table_name}, 오차 약 ±1.5mL)')
        for name, v in (('speed', speed), ('tilt_speed', tspeed)):
            if not 0 < v <= MAX_SPEED:
                raise Stop(f'{name} {v}% 는 안 돼요 (0 < v <= {MAX_SPEED})')
        if not 0 <= wait <= 30:
            raise Stop('wait 는 0~30초')
        pl = plan(data, angle, src)
        N, src_name = pick_names(data, src)
        grasp_pct = (data.get('gripper') or {}).get('grasp', 65)

        print(f'집을 튜브: {src} {src_name} ({N["GRASP"]})')
        print(f'파일: {path}\n이동 {speed}%  기울이기 {tspeed}%  목표 {angle:g}°  기다리기 {wait:g}초')
        print(f'  입구(따르는 자리) x {pl["mouth"][0]:.1f}  y {pl["mouth"][1]:.1f}  z {pl["mouth"][2]:.1f}')
        print(f'  CM3_POUR_LIFT 튜브 각도 {pl["lift_angle"]:.1f}° (0 이면 똑바로 섬)')
        print(f'  시작점 위   {fmt(pl["start_up"])}')
        print(f'  시작점 {pl["a0"]:g}° {fmt(pl["start"])}')
        for a, p in zip(pl['angles'], pl['poses']):
            print(f'  {a:5.1f}°      {fmt(p)}')
        if P('dry_run'):
            return

        io = c.CmdIO(node)
        if not io.wait_ready(5.0):
            raise c.CommandError('cmd_server가 없어요. 다른 터미널에서 ros2_cmd_server 를 켜세요')

        # 점 등록. cmd_server 는 번호를 1부터 빈칸 없이 이어서 받아야 한다 (건너뛰면 -1).
        #   JNT 1 PICK_SAFE, 2 PICK_LIFT, 3 POUR_LIFT
        #   CART 1 PICK_PRE, 2 GRASP, 3 PICK_LIFT, 4 POUR_LIFT, 5 PICK_SAFE, 6 시작점 위, 7 시작점, 8~ 기울이기
        io.call_ok(c.act_gripper())
        io.call_ok(c.jnt_point(1, pts[N['SAFE']]['joints_deg']))
        io.call_ok(c.jnt_point(2, pts[N['LIFT']]['joints_deg']))
        io.call_ok(c.jnt_point(3, pts['CM3_POUR_LIFT']['joints_deg']))
        for pid, n in ((1, N['PRE']), (2, N['GRASP']), (3, N['LIFT']),
                       (4, 'CM3_POUR_LIFT'), (5, N['SAFE'])):
            io.call_ok(c.cart_point(pid, pts[n]['tcp']))
        io.call_ok(c.cart_point(ID_UP, pl['start_up']))
        io.call_ok(c.cart_point(ID_START, pl['start']))
        tilt_ids = []
        for i, p in enumerate(pl['poses']):
            io.call_ok(c.cart_point(ID_TILT0 + i, p))
            tilt_ids.append(ID_TILT0 + i)

        print(f'\n{src_name} 튜브가 {N["GRASP"]} 칸에 있는지, 깔때기가 MIX 에 꽂혔는지, E-STOP 에 손이 닿는지 확인하세요.')
        if input('움직이려면 MOVE 입력: ').strip() != 'MOVE':
            raise Stop('취소했어요 (MOVE 를 안 쳐서 안 움직였어요)')
        time.sleep(P('grip_settle_s'))

        def ask(desc):
            if P('step'):
                if input(f'  → {desc}. Enter = 진행, q = 끝: ').strip().lower() == 'q':
                    raise Stop('끝냈어요 (그리퍼 상태 그대로)')
            else:
                print(f'  → {desc}')

        def move(cmd, desc, tcp=None, joints=None, quiet=False):
            if not quiet:
                ask(desc)
            io.call_ok(cmd)
            io.wait_arrive(tcp=tcp, joints=joints)

        def grip(pct, desc):
            ask(desc)
            io.call_ok(c.move_gripper(pct))
            time.sleep(P('grip_settle_s'))

        # 집기
        grip(100, '그리퍼 열기')
        move(c.movej(1, speed), f'MoveJ → {N["SAFE"]}', joints=pts[N['SAFE']]['joints_deg'])
        move(c.movel(1, speed), f'MoveL → {N["PRE"]}', tcp=pts[N['PRE']]['tcp'])
        move(c.movel(2, speed), f'MoveL → {N["GRASP"]}', tcp=pts[N['GRASP']]['tcp'])
        grip(grasp_pct, f'잡기 ({grasp_pct}%)')
        move(c.movel(3, speed), f'MoveL → {N["LIFT"]}', tcp=pts[N['LIFT']]['tcp'])
        move(c.movej(3, speed), 'MoveJ → CM3_POUR_LIFT (깔때기 위)', joints=pts['CM3_POUR_LIFT']['joints_deg'])

        # 따르기
        move(c.movel(ID_UP, speed), f'MoveL → 시작점 위 ({pl["a0"]:g}°)', tcp=pl['start_up'])
        move(c.movel(ID_START, speed), f'MoveL → 시작점 ({pl["a0"]:g}°, 입구가 따르는 자리)', tcp=pl['start'])
        ask(f'{angle:g}° 까지 기울이기 ({len(tilt_ids)}번에 나눠서) → {wait:g}초 → 세우기')
        for pid, p in zip(tilt_ids, pl['poses']):
            move(c.movel(pid, tspeed), '', tcp=p, quiet=True)
        print(f'  {angle:g}° 에서 {wait:g}초 기다려요')
        time.sleep(wait)
        back = list(zip(tilt_ids, pl['poses']))[:-1][::-1] + [(ID_START, pl['start'])]
        for pid, p in back:
            move(c.movel(pid, tspeed), '', tcp=p, quiet=True)
        time.sleep(P('drip_s'))                                   # 마지막 물방울
        print(f'  {pl["a0"]:g}° 로 세웠어요')

        # 돌려놓기
        move(c.movel(ID_UP, speed), 'MoveL → 시작점 위', tcp=pl['start_up'])
        move(c.movel(4, speed), 'MoveL → CM3_POUR_LIFT', tcp=pts['CM3_POUR_LIFT']['tcp'])
        move(c.movej(2, speed), f'MoveJ → {N["LIFT"]} (집는 칸 위)', joints=pts[N['LIFT']]['joints_deg'])
        move(c.movel(2, speed), f'MoveL → {N["GRASP"]} (꽂기)', tcp=pts[N['GRASP']]['tcp'])
        grip(100, '그리퍼 열기')
        move(c.movel(1, speed), f'MoveL → {N["PRE"]}', tcp=pts[N['PRE']]['tcp'])
        move(c.movel(5, speed), f'MoveL → {N["SAFE"]}', tcp=pts[N['SAFE']]['tcp'])
        print(f'{src_name} 튜브에서 따르고 돌려놓았어요. color_measure 로 수면·색을 보세요.')
        if ml > 0:
            print(f'예상: {ml:g}mL 따름, 튜브에 {have - ml:g}mL 남음')
    except Stop as e:
        print('멈춤:', e)
        code = 1
    except KeyboardInterrupt:
        print('\nCtrl+C: 정지합니다')
        if io is not None:
            io.stop()
        code = 1
    except c.CommandError as e:
        print('오류:', e)
        if io is not None:
            io.stop()
        code = 1
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
    raise SystemExit(code)


if __name__ == '__main__':
    main()
