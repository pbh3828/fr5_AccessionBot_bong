"""M0 첫 확인 도구: ROS 없이 SDK로 접속해서 관절값·상태·그리퍼를 읽는다.

ros2 run fr5_driver fr5_check                  # 읽기만
ros2 run fr5_driver fr5_check --gripper        # 그리퍼 열기 -> 닫기 -> 열기 (주변 확인!)
ros2 run fr5_driver fr5_check --ip 192.168.57.2
"""
import argparse
import math
import time

from fr5_driver.sdk_wrapper import Fr5Sdk


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--ip', default='192.168.57.2')
    ap.add_argument('--gripper', action='store_true', help='그리퍼를 실제로 움직여 본다')
    args = ap.parse_args(argv)

    sdk = Fr5Sdk()
    print(f'[1] 접속 {args.ip} ...')
    sdk.connect(args.ip)
    print('    OK')

    q = sdk.joints_rad()
    print('[2] 관절값(도):', [round(math.degrees(v), 2) for v in q])
    print('[3] 상태:', sdk.status())

    try:
        print('[4] 그리퍼 벌림 %:', sdk.gripper_pos_pct())
    except Exception as e:  # noqa: BLE001
        print('    그리퍼 읽기 실패:', e)

    if args.gripper:
        print('[5] 그리퍼 init -> 100% -> 0% -> 100%')
        sdk.gripper_init()
        for pct in (100, 0, 100):
            sdk.gripper_move(pct, force_pct=30, vel_pct=30)
            time.sleep(2.0)
            print(f'    목표 {pct}% -> 현재 {sdk.gripper_pos_pct():.1f}%')
    sdk.close()
    print('끝')


if __name__ == '__main__':
    main()
