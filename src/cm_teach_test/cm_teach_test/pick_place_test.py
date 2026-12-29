"""pick_place_test - teach_points.yaml의 순서대로 cmd_server로 튜브를 옮긴다.

    ros2 run cm_teach_test pick_place_test --ros-args -p dry_run:=true   # 명령만 출력
    ros2 run cm_teach_test pick_place_test                               # 실제 실행, 단계마다 Enter
    파라미터: speed(기본 yaml의 speed_pct, 최대 30), step(true면 단계마다 Enter),
             points_file, grip_settle_s(그리퍼 명령 뒤 기다리는 초, 기본 1.5)

단계마다: Enter = 진행, s = 이 단계 건너뛰기, q = 끝. Ctrl+C = StopMotion 후 종료.
"""
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from cm_teach_test import cmd_io as c
from cm_teach_test import teach_file

MAX_SPEED = 30.0


def plan_commands(data, ids, speed):
    """(설명, [명령 문자열...]) 목록. dry_run 출력과 실제 실행이 같은 목록을 쓴다."""
    pts, grip = data['points'], data['gripper']
    setup = [c.act_gripper()]
    for name, pid in ids.items():
        setup.append(c.jnt_point(pid, pts[name]['joints_deg']))
        setup.append(c.cart_point(pid, pts[name]['tcp']))
    steps = []
    for item in data['sequence']:
        kind, arg = teach_file.step_of(item)
        if kind == 'movej':
            steps.append((f'MoveJ → {arg}', kind, c.movej(ids[arg], speed)))
        elif kind == 'movel':
            steps.append((f'MoveL → {arg}', kind, c.movel(ids[arg], speed)))
        elif kind == 'gripper':
            steps.append((f'그리퍼 {arg} ({grip[arg]}%)', kind, c.move_gripper(grip[arg])))
        elif kind == 'wait':
            steps.append((f'{float(arg):g}초 멈춤', kind, None))
        else:
            steps.append((f'확인: {arg}', kind, None))
    return setup, steps


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('pick_place_test')
    for k, v in (('dry_run', False), ('speed', 0.0), ('step', True),
                 ('points_file', ''), ('grip_settle_s', 1.5)):
        node.declare_parameter(k, v)
    P = lambda k: node.get_parameter(k).value  # noqa: E731
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    dry = P('dry_run')
    path = teach_file.find_file(P('points_file') or None)
    data = teach_file.load(path)
    speed = float(P('speed') or data.get('speed_pct', 10))
    code = 0
    io = None
    try:
        if not 0 < speed <= MAX_SPEED:
            raise SystemExit(f'속도 {speed}%는 안 돼요 (0 < speed <= {MAX_SPEED})')

        start_tcp = None
        if not dry:
            io = c.CmdIO(node)
            if not io.wait_ready(5.0):
                raise c.CommandError('cmd_server가 없어요. 다른 터미널에서 '
                                     'ros2 run fairino_hardware_v3_9_7 ros2_cmd_server')
            start_tcp = io.tcp_pose()

        problems = teach_file.preflight(data, start_tcp)
        if problems:
            print('실행 전 검사 실패 (로봇은 안 움직였어요):')
            for p in problems:
                print('  -', p)
            raise SystemExit(2)

        ids = teach_file.point_ids(data)
        setup, steps = plan_commands(data, ids, speed)
        print(f'파일: {path}\n속도 {speed}%  모드: {"dry-run" if dry else "LIVE"}')
        print('준비 명령:')
        for cmd in setup:
            print('   ', cmd)
        print('순서:')
        for i, (desc, _, cmd) in enumerate(steps, 1):
            print(f'  {i:2d}. {desc:24s} {cmd or ""}')
        if dry:
            return

        print('\n빈 튜브인지, place 구멍이 비었는지, E-STOP에 손이 닿는지 확인하세요.')
        if input('실제로 움직이려면 MOVE 입력: ').strip() != 'MOVE':
            print('취소했어요. (MOVE 를 안 쳐서 안 움직였어요)')
            raise SystemExit(1)

        for cmd in setup:
            io.call_ok(cmd)
        time.sleep(P('grip_settle_s'))           # ActGripper 직후 여유

        for i, (desc, kind, cmd) in enumerate(steps, 1):
            if kind == 'wait':
                print(f'[{i}/{len(steps)}] {desc}')
                time.sleep(float(teach_file.step_of(data['sequence'][i - 1])[1]))
                continue
            if kind == 'check':
                if input(f'[{i}/{len(steps)}] {desc}. Enter = 계속, q = 끝: ').strip().lower() == 'q':
                    print('끝냈어요.')
                    return
                continue
            if P('step'):
                ans = input(f'[{i}/{len(steps)}] {desc}. Enter = 진행, s = 건너뛰기, q = 끝: ')
                ans = ans.strip().lower()
                if ans == 'q':
                    print('끝냈어요.')
                    return
                if ans == 's':
                    continue
            else:
                print(f'[{i}/{len(steps)}] {desc}')
            io.call_ok(cmd)
            if kind in ('movej', 'movel'):
                # 이동 끝 신호 + 실제 도착을 같이 본다 (그리퍼 직후 신호가 먼저 '끝남'으로 읽히는 문제)
                target = data['points'][teach_file.step_of(data['sequence'][i - 1])[1]]
                if kind == 'movej':
                    io.wait_arrive(joints=target['joints_deg'])
                else:
                    io.wait_arrive(tcp=target['tcp'])
            else:
                time.sleep(P('grip_settle_s'))
        print('순서를 모두 끝냈어요.')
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
        ex.shutdown()                      # 스레드를 먼저 멈춰야 종료 때 Aborted가 안 난다
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
    raise SystemExit(code)


if __name__ == '__main__':
    main()
