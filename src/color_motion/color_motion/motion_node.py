"""motion_node: /motion/skill 액션 서버 (P04 3.5, P05 6절)."""
import os

import rclpy
from color_interfaces.action import Skill
from color_interfaces.msg import GripperState
from color_interfaces.srv import GripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from color_bringup import config
from color_motion.moveit_client import MoveItClient
from color_motion.pour_table import PourTable
from color_motion.skills import Cancelled, Skills

ROBOT_KEYS = ['vel_scale', 'acc_scale', 'liquid_vel_scale', 'liquid_acc_scale',
              'joint_names', 'planning_group', 'tcp_link', 'planning_time_s']


class MotionNode(Node):
    def __init__(self):
        super().__init__('motion')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('data_dir', config.default_data_dir())
        cfg_dir = self.get_parameter('config_dir').value
        self.robot = config.load('robot.yaml', cfg_dir)
        self.cell = config.load('cell.yaml', cfg_dir)
        color = config.load('color.yaml', cfg_dir)

        miss = config.missing(self.robot, ROBOT_KEYS)
        if miss:
            self.get_logger().error(f'robot.yaml 값이 비어 있어요(208): {miss}. 액션을 열지 않습니다')
            return

        pt_path = os.path.join(cfg_dir, color.get('pour_table_file') or 'pour_table.csv')
        self.pour_table = PourTable.load(pt_path) if os.path.exists(pt_path) else PourTable([])
        if not len(self.pour_table):
            self.get_logger().warn('따르기 표가 비어 있어요. POUR는 208을 냅니다')

        cb = ReentrantCallbackGroup()
        self.grip_state = None
        self.create_subscription(GripperState, '/gripper/state',
                                 lambda m: setattr(self, 'grip_state', m), 10, callback_group=cb)
        self.grip_cli = self.create_client(GripperCommand, '/gripper/command', callback_group=cb)

        self.mv = MoveItClient(self, self.robot['planning_group'], self.robot['joint_names'],
                               self.robot['tcp_link'], self.robot['planning_time_s'], cb)
        self.skills = Skills(self, self.mv, self.robot, self.cell, self.pour_table)
        self.busy = False
        self.server = ActionServer(self, Skill, '~/skill', execute_callback=self.execute,
                                   goal_callback=self.on_goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=cb)
        # TODO(M1): 시작할 때 작업대·검사 위치 상자·카메라 지지대를 add_box로 등록
        self.get_logger().info('motion 준비 완료 (/motion/skill)')

    def on_goal(self, goal):
        if self.busy:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, gh):
        self.busy = True
        goal = gh.request
        fb = Skill.Feedback()

        def feedback(stage, progress):
            fb.stage, fb.progress = stage, float(progress)
            gh.publish_feedback(fb)

        result = Skill.Result()
        try:
            code, poured = self.skills.run(goal, gh, feedback)
            result.code, result.poured_ml = int(code), float(poured)
            if code == 0:
                gh.succeed()
            else:
                gh.abort()
        except Cancelled:
            gh.canceled()
        finally:
            self.busy = False
        self.get_logger().info(f'skill {goal.skill} {goal.slot} -> code {result.code}')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MotionNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
