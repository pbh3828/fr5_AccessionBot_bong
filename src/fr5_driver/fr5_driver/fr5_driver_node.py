"""fr5_driver (P04 3.6, P05 7절).

제공: 액션 /fr5_arm_controller/follow_joint_trajectory, 토픽 /joint_states(50Hz)
      /robot/status(10Hz) /gripper/state(20Hz), 서비스 /gripper/command /robot/stop
sim:=true 이면 SDK에 접속하지 않고 궤적 액션·관절 상태도 열지 않는다(MoveIt 가짜 컨트롤러 담당).
"""
import threading
import time

import rclpy
from color_interfaces.msg import GripperState, RobotStatus
from color_interfaces.srv import GripperCommand
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from color_bringup import config
from fr5_driver.sdk_wrapper import Fr5Sdk, SdkError
from fr5_driver.trajectory import max_abs_diff_deg, resample

CODE_OK, CODE_ROBOT_ERROR = 0, 206
ROBOT_KEYS = ['ip', 'servo_dt', 'start_tol_deg', 'goal_tol_deg', 'gripper_min_mm',
              'gripper_max_mm', 'joint_names']
QOS_STATUS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)


class Fr5DriverNode(Node):
    def __init__(self):
        super().__init__('fr5_driver')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('sim', False)
        self.sim = self.get_parameter('sim').value
        self.cfg = config.load('robot.yaml', self.get_parameter('config_dir').value)
        miss = config.missing(self.cfg, ROBOT_KEYS)
        if miss:
            self.get_logger().error(f'robot.yaml 값이 비어 있어요(208): {miss}')
            raise SystemExit(1)

        self.joint_names = list(self.cfg['joint_names'])
        self.g_min, self.g_max = self.cfg['gripper_min_mm'], self.cfg['gripper_max_mm']
        self.sdk = Fr5Sdk()
        self.q = None                       # 마지막 관절값 (서보 루프 중엔 루프가 갱신)
        self.executing = False
        self.abort_flag = threading.Event()
        self.grip = dict(width_mm=self.g_max, holding=False, moving=False, closed_cmd=False)

        cb = ReentrantCallbackGroup()
        self.pub_status = self.create_publisher(RobotStatus, '/robot/status', QOS_STATUS)
        self.pub_grip = self.create_publisher(GripperState, '/gripper/state', QOS_STATUS)
        self.create_service(GripperCommand, '/gripper/command', self.on_gripper, callback_group=cb)
        self.create_service(Trigger, '/robot/stop', self.on_stop, callback_group=cb)

        if self.sim:
            self.create_timer(0.1, self.pub_sim_status)
            self.create_timer(0.05, self.pub_gripper_state)
            self.get_logger().info('sim 모드: SDK 접속 안 함, 궤적은 MoveIt 가짜 컨트롤러')
            return

        try:
            self.sdk.connect(self.cfg['ip'])
            self.q = self.sdk.joints_rad()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'SDK 접속 실패(206): {e}')
            raise SystemExit(1)
        try:
            self.sdk.gripper_init()
        except SdkError as e:
            self.get_logger().warn(f'그리퍼 초기화 실패: {e}')

        self.pub_js = self.create_publisher(JointState, '/joint_states', QOS_STATUS)
        poll = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.02, self.pub_joint_states, callback_group=poll)
        self.create_timer(0.1, self.pub_robot_status, callback_group=poll)
        self.create_timer(0.05, self.pub_gripper_state, callback_group=poll)
        self.traj_server = ActionServer(
            self, FollowJointTrajectory, '/fr5_arm_controller/follow_joint_trajectory',
            execute_callback=self.execute, goal_callback=self.on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.get_logger().info(f'FR5 접속 완료 {self.cfg["ip"]}, exec_mode={self.cfg.get("exec_mode")}')

    # ================================================= 발행
    def pub_joint_states(self):
        if not self.executing:
            try:
                self.q = self.sdk.joints_rad()
            except SdkError as e:
                self.get_logger().warn(f'관절값 읽기 실패: {e}', throttle_duration_sec=2.0)
                return
        if self.q is None:
            return
        js = JointState(name=self.joint_names, position=list(self.q))
        js.header.stamp = self.get_clock().now().to_msg()
        self.pub_js.publish(js)

    def pub_robot_status(self):
        st = self.sdk.status() if self.sdk.connected else dict(connected=False, estop=False,
                                                                moving=False, error_code=0)
        st['moving'] = st['moving'] or self.executing
        self.pub_status.publish(RobotStatus(**st))

    def pub_sim_status(self):
        self.pub_status.publish(RobotStatus(connected=True, estop=False, moving=False, error_code=0))

    def pub_gripper_state(self):
        if not self.sim and not self.grip['moving']:
            try:
                self.grip['width_mm'] = self.pct_to_mm(self.sdk.gripper_pos_pct())
            except SdkError:
                pass
        empty = self.cfg.get('empty_width_mm')
        self.grip['holding'] = bool(self.grip['closed_cmd'] and empty is not None
                                    and self.grip['width_mm'] > empty)
        self.pub_grip.publish(GripperState(width_mm=float(self.grip['width_mm']),
                                           holding=self.grip['holding'],
                                           moving=self.grip['moving']))

    def pct_to_mm(self, pct):
        return self.g_min + pct * (self.g_max - self.g_min) / 100.0

    # ================================================= 서비스
    def on_gripper(self, req, res):
        if self.sim:
            self.grip.update(width_mm=self.pct_to_mm(req.position_pct), moving=False,
                             closed_cmd=req.position_pct < 50)
            res.width_mm, res.holding, res.code = float(self.grip['width_mm']), True, CODE_OK
            return res
        self.grip['moving'] = True
        try:
            self.sdk.gripper_move(req.position_pct, req.force_pct, req.speed_pct)
            t_end = time.monotonic() + 3.0
            last = None
            while time.monotonic() < t_end:        # 멈출 때까지 (최대 3s)
                pct = self.sdk.gripper_pos_pct()
                if last is not None and abs(pct - last) < 0.2:
                    break
                last = pct
                time.sleep(0.1)
            else:
                raise SdkError('gripper timeout', -1)
            self.grip['width_mm'] = self.pct_to_mm(pct)
            self.grip['closed_cmd'] = req.position_pct < 50
            res.code = CODE_OK
        except SdkError as e:
            self.get_logger().error(f'그리퍼 실패(206): {e}')
            res.code = CODE_ROBOT_ERROR
        finally:
            self.grip['moving'] = False
        empty = self.cfg.get('empty_width_mm')
        res.width_mm = float(self.grip['width_mm'])
        res.holding = bool(self.grip['closed_cmd'] and empty is not None and res.width_mm > empty)
        return res

    def on_stop(self, req, res):
        self.abort_flag.set()
        if not self.sim:
            try:
                self.sdk.stop()
            except SdkError as e:
                res.success, res.message = False, str(e)
                return res
        res.success, res.message = True, 'stopped'
        return res

    # ================================================= 궤적 (P05 7.3)
    def on_goal(self, goal):
        if self.executing:
            self.get_logger().warn('실행 중이라 새 궤적 거부')
            return GoalResponse.REJECT
        names = list(goal.trajectory.joint_names)
        if sorted(names) != sorted(self.joint_names):
            self.get_logger().error(f'관절 이름이 달라요: {names}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, gh):
        traj = gh.request.trajectory
        order = [list(traj.joint_names).index(n) for n in self.joint_names]
        times = [p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points]
        pos = [[p.positions[i] for i in order] for p in traj.points]
        vel = [[p.velocities[i] for i in order] for p in traj.points] \
            if all(len(p.velocities) for p in traj.points) else None
        result = FollowJointTrajectory.Result()

        # 1. 시작점 확인
        q_now = self.sdk.joints_rad()
        if max_abs_diff_deg(pos[0], q_now) > self.cfg['start_tol_deg']:
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
            result.error_string = '시작점이 현재 관절값과 달라요'
            gh.abort()
            return result

        # 2. 다시 나누기
        dt = float(self.cfg['servo_dt'])
        samples = resample(times, pos, vel, dt)

        # 3~4. 서보 루프
        self.executing = True
        self.abort_flag.clear()
        try:
            self.sdk.servo_start()
            t0 = time.perf_counter()
            for k, q in enumerate(samples):
                if k % 20 == 0:
                    if gh.is_cancel_requested or self.abort_flag.is_set():
                        self.sdk.stop()
                        self.sdk.servo_end()
                        gh.canceled()
                        return result
                    st = self.sdk.status()
                    if st['estop'] or st['error_code']:
                        self.get_logger().error(f'실행 중 오류/E-STOP: {st}')
                        self.sdk.stop()
                        self.sdk.servo_end()
                        result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                        gh.abort()
                        return result
                self.sdk.servo_j(q, dt)
                self.q = list(q)
                sleep = t0 + (k + 1) * dt - time.perf_counter()
                if sleep > 0:
                    time.sleep(sleep)
            self.sdk.servo_end()
        except SdkError as e:
            self.get_logger().error(f'서보 실패(206): {e}')
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = str(e)
            gh.abort()
            return result
        finally:
            self.executing = False

        # 5. 끝점 확인
        time.sleep(0.1)
        q_end = self.sdk.joints_rad()
        err = max_abs_diff_deg(pos[-1], q_end)
        if err > self.cfg['goal_tol_deg']:
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
            result.error_string = f'끝점 오차 {err:.2f}°'
            gh.abort()
            return result
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        gh.succeed()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = Fr5DriverNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node.sdk.connected:
            node.sdk.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
