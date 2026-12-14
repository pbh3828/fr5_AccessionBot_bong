"""task_manager_node (P04 3.1, P05 2절).

상태 머신은 작업 스레드에서 돈다. 이 노드는 상태 머신의 `io` 역할을 한다:
서비스·액션을 비동기로 부르고 threading.Event로 결과를 기다린다.
"""
import os
import threading
import time

import rclpy
from color_interfaces.action import Skill
from color_interfaces.msg import CellState as CellStateMsg
from color_interfaces.msg import ColorReading, RobotStatus, TaskState
from color_interfaces.srv import (Capture, CheckFunnel, CheckSlot, Command, FindRacks,
                                  GetReading, PlanRecipe)
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from color_app.cell_state import CellState
from color_app.codes import Code, load_table
from color_app.db import Db
from color_app.state_machine import StateMachine
from color_bringup import config
from color_model.core import delta_e

SERVICE_TIMEOUT_S = 5.0
SKILL_TIMEOUT_S = 60.0
COLOR_KEYS = ['pour_order', 'min_ml', 'shot_ml', 'pass_delta_e', 'max_corrections',
              'source_full_ml', 'reserve_ml', 'mix_max_ml']

QOS_STATE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_STATUS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)


class TaskManagerNode(Node):
    def __init__(self):
        super().__init__('task_manager')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('data_dir', config.default_data_dir())
        cfg_dir = self.get_parameter('config_dir').value
        data_dir = self.get_parameter('data_dir').value

        self.p = config.load('color.yaml', cfg_dir)
        miss = config.missing(self.p, COLOR_KEYS)
        if miss:
            raise RuntimeError(f'color.yaml 값이 비어 있어요(208): {miss}')

        self.cb = ReentrantCallbackGroup()
        self.status = dict(connected=False, estop=False, moving=False, error_code=0)
        self._skill_handle = None

        # 클라이언트
        mk = lambda t, n: self.create_client(t, n, callback_group=self.cb)  # noqa: E731
        self.cli = {
            'find_racks': mk(FindRacks, '/cell_vision/find_racks'),
            'check_slot': mk(CheckSlot, '/cell_vision/check_slot'),
            'check_funnel': mk(CheckFunnel, '/cell_vision/check_funnel'),
            'capture': mk(Capture, '/inspect/capture'),
            'get_reading': mk(GetReading, '/inspect/get_reading'),
            'plan': mk(PlanRecipe, '/color_model/plan'),
        }
        self.skill_cli = ActionClient(self, Skill, '/motion/skill', callback_group=self.cb)

        # 발행·구독
        self.pub_task = self.create_publisher(TaskState, '/task/state', QOS_STATE)
        self.pub_cell = self.create_publisher(CellStateMsg, '/cell/state', QOS_STATE)
        self.create_subscription(RobotStatus, '/robot/status', self.on_robot_status,
                                 QOS_STATUS, callback_group=self.cb)

        # 상태 머신
        cell = CellState(os.path.join(data_dir, 'cell_state.yaml'),
                         self.p['source_full_ml'], self.p['reserve_ml'],
                         self.p['mix_max_ml']).load()
        self._db_path = os.path.join(data_dir, 'colorbot.db')
        self.sm = StateMachine(self, cell, None, self.p, load_table(cfg_dir), delta_e)

        self.create_service(Command, '/task/command', self.on_command, callback_group=self.cb)
        self.create_timer(1.0, lambda: self.publish_state(self.sm), callback_group=self.cb)

        self.worker = threading.Thread(target=self._work, daemon=True)
        self.worker.start()
        self.get_logger().info('task_manager 준비 완료 (IDLE)')

    def _work(self):
        # sqlite 연결은 작업 스레드에서 만든다 (스레드를 넘기지 않음)
        self.sm.db = Db(self._db_path)
        self.publish_state(self.sm)
        self.sm.run()

    # ================================================= 콜백
    def on_command(self, req, res):
        ok, code, msg = self.sm.on_command(req.command, req.source)
        res.accepted, res.code, res.message = ok, int(code), msg
        self.get_logger().info(f'command {req.command} {req.source!r} -> {int(code)} {msg}')
        self.publish_state(self.sm)
        return res

    def on_robot_status(self, msg):
        was = self.status.get('estop')
        self.status = dict(connected=msg.connected, estop=msg.estop,
                           moving=msg.moving, error_code=msg.error_code)
        if msg.estop and not was:
            self.get_logger().warn('E-STOP 감지 (210)')
            self.sm.on_estop()

    # ================================================= 기다리기
    def _wait(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        t_end = time.monotonic() + timeout
        while not done.wait(0.05):
            if self.sm.abort_event.is_set():
                return 'abort'
            if time.monotonic() > t_end:
                return 'timeout'
        return 'done'

    def call(self, name, req, timeout=SERVICE_TIMEOUT_S):
        cli = self.cli[name]
        if not cli.service_is_ready():
            self.get_logger().error(f'{cli.srv_name} 응답 없음 (209)')
            return None, Code.NO_RESPONSE
        t0 = time.monotonic()
        fut = cli.call_async(req)
        r = self._wait(fut, timeout)
        if r == 'abort':
            return None, Code.OK          # 상태 머신이 Abort를 던진다
        if r == 'timeout':
            self.get_logger().error(f'{cli.srv_name} 시간 초과 (209)')
            return None, Code.NO_RESPONSE
        resp = fut.result()
        self.get_logger().info(f'{cli.srv_name} code={resp.code} {time.monotonic() - t0:.2f}s')
        return resp, Code(resp.code)

    # ================================================= 상태 머신 io
    def robot_status(self):
        return dict(self.status)

    def check_nodes(self):
        missing = [c.srv_name for c in self.cli.values() if not c.wait_for_service(timeout_sec=1.0)]
        if not self.skill_cli.wait_for_server(timeout_sec=1.0):
            missing.append('/motion/skill')
        if missing:
            self.get_logger().error(f'서비스가 없어요(208): {missing}')
            return Code.CONFIG_MISSING
        return Code.OK

    def skill(self, kind, slot='', amount_ml=0.0, source_ml=0.0, view_deg=0.0):
        goal = Skill.Goal(skill=getattr(Skill.Goal, kind), slot=slot, amount_ml=float(amount_ml),
                          source_ml=float(source_ml), view_deg=float(view_deg), speed_scale=0.0)
        if not self.skill_cli.server_is_ready():
            return 0.0, Code.NO_RESPONSE
        self.get_logger().info(f'skill {kind} {slot} {amount_ml:.2f}mL')
        fut = self.skill_cli.send_goal_async(goal)
        r = self._wait(fut, SERVICE_TIMEOUT_S)
        if r != 'done':
            return 0.0, (Code.OK if r == 'abort' else Code.NO_RESPONSE)
        handle = fut.result()
        if not handle.accepted:
            return 0.0, Code.PLAN_FAIL
        self._skill_handle = handle
        rfut = handle.get_result_async()
        r = self._wait(rfut, SKILL_TIMEOUT_S)
        self._skill_handle = None if r == 'done' else self._skill_handle
        if r == 'abort':
            return 0.0, Code.OK
        if r == 'timeout':
            self.cancel_skill()
            return 0.0, Code.NO_RESPONSE
        result = rfut.result().result
        return float(result.poured_ml), Code(result.code)

    def cancel_skill(self):
        h = self._skill_handle
        if h is not None:
            self.get_logger().warn('Skill 취소')
            h.cancel_goal_async()
            self._skill_handle = None

    def upright(self):
        # TODO(M3): 따르던 튜브 세우기만 하는 동작. Skill에 별도 상수가 없어 motion과 정해야 함
        self.get_logger().warn('upright: 아직 구현 안 됨')

    def find_racks(self):
        return self.call('find_racks', FindRacks.Request())[1]

    def check_slot(self, slot):
        return self.call('check_slot', CheckSlot.Request(slot=slot))[1]

    def check_funnel(self):
        return self.call('check_funnel', CheckFunnel.Request())[1]

    def capture(self, view_deg, tag):
        return self.call('capture', Capture.Request(view_deg=int(view_deg), tag=tag))[1]

    def get_reading(self):
        resp, code = self.call('get_reading', GetReading.Request())
        return (resp.reading if resp else None), code

    def plan(self, mode, target, current, cell):
        req = PlanRecipe.Request(mode=mode, target=target or ColorReading(),
                                 current=current or ColorReading(), cell=cell.to_msg())
        resp, code = self.call('plan', req)
        return (resp.recipe if resp else None), code

    def publish_state(self, sm):
        ctx = sm.ctx
        msg = TaskState(state=sm.state, prev_state=sm.prev_state, run_id=ctx.run_id,
                        round=ctx.round, max_corrections=int(self.p['max_corrections']),
                        last_code=int(ctx.last_code), message=sm.message,
                        delta_e=float(ctx.delta_e), passed=ctx.passed,
                        fail_reason=ctx.fail_reason)
        if ctx.target is not None:
            msg.target = ctx.target
        if ctx.result is not None:
            msg.result = ctx.result
        self.pub_task.publish(msg)
        self.pub_cell.publish(sm.cell.to_msg())


def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.sm.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
