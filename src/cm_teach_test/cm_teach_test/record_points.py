"""record_points - 지금 로봇 자세(관절 + TCP)를 teach_points.yaml에 기록한다.

펜던트나 웹앱으로 팔을 원하는 자세에 둔 뒤 이 도구에서 이름을 골라 Enter.
로봇은 움직이지 않는다 (읽기만 한다).

    ros2 run cm_teach_test record_points
    ros2 run cm_teach_test record_points --ros-args -p points_file:=/경로/teach_points.yaml
"""
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor

from cm_teach_test import teach_file
from cm_teach_test.cmd_io import CmdIO, CommandError


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('record_points')
    node.declare_parameter('points_file', '')
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    path = teach_file.find_file(node.get_parameter('points_file').value or None)
    data = teach_file.load(path)
    data.setdefault('points', {})
    print('파일:', path)

    try:
        io = CmdIO(node)
        if not io.wait_ready(5.0):
            raise CommandError('cmd_server가 없어요. 다른 터미널에서 '
                               'ros2 run fairino_hardware_v3_9_7 ros2_cmd_server')
        while True:
            names = list(data['points'])
            print()
            for i, n in enumerate(names, 1):
                done = data['points'][n] and data['points'][n].get('joints_deg') is not None
                print(f'  {i}. {n} {"(기록됨)" if done else ""}')
            ans = input('기록할 점: 번호 또는 새 이름 (빈 줄 = 끝): ').strip()
            if not ans:
                break
            name = names[int(ans) - 1] if ans.isdigit() and 0 < int(ans) <= len(names) else ans
            q = io.joints_deg()
            tcp = io.tcp_pose()
            print(f'  {name}: 관절 {[round(v, 2) for v in q]}')
            print(f'  {" " * len(name)}  TCP  {[round(v, 2) for v in tcp]}')
            if input('  저장할까요? [Enter=예 / n=아니오]: ').strip().lower() == 'n':
                continue
            data['points'][name] = {'joints_deg': [round(v, 3) for v in q],
                                    'tcp': [round(v, 3) for v in tcp]}
            teach_file.save(path, data)
            print('  저장했어요')
    except (CommandError, KeyboardInterrupt, EOFError) as e:
        print('\n끝:', e or '')
    finally:
        ex.shutdown()                      # 스레드를 먼저 멈춰야 종료 때 Aborted가 안 난다
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
