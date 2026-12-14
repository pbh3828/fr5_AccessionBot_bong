"""move_group 인터페이스를 rclpy로 직접 부른다 (P05 6.2).

Humble 바이너리에는 moveit_py가 없어서 서비스·액션을 직접 부른다.
  계획      /plan_kinematic_path      (moveit_msgs/srv/GetMotionPlan)
  직교 경로 /compute_cartesian_path   (moveit_msgs/srv/GetCartesianPath)
  실행      /execute_trajectory       (moveit_msgs/action/ExecuteTrajectory, 취소 가능)
  충돌 물체 /apply_planning_scene     (moveit_msgs/srv/ApplyPlanningScene)
  역기구학  /compute_ik               (moveit_msgs/srv/GetPositionIK)

모든 메서드는 액션 서버 콜백(작업 스레드)에서 부르고, 결과를 Event로 기다린다.
"""
import threading
import time

from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints,
                             JointConstraint, MoveItErrorCodes, PlanningScene,
                             PositionIKRequest, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPositionIK
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive

CODE_OK, CODE_ROBOT_ERROR, CODE_PLAN_FAIL = 0, 206, 207
WORLD = 'world'


def _wait(future, timeout):
    ev = threading.Event()
    future.add_done_callback(lambda _: ev.set())
    return ev.wait(timeout)


class MoveItClient:
    def __init__(self, node, group, joint_names, tcp_link, planning_time, cb_group=None):
        self.node = node
        self.log = node.get_logger()
        self.group = group
        self.joint_names = joint_names
        self.tcp_link = tcp_link
        self.planning_time = planning_time
        kw = dict(callback_group=cb_group)
        self.plan_cli = node.create_client(GetMotionPlan, '/plan_kinematic_path', **kw)
        self.cart_cli = node.create_client(GetCartesianPath, '/compute_cartesian_path', **kw)
        self.scene_cli = node.create_client(ApplyPlanningScene, '/apply_planning_scene', **kw)
        self.ik_cli = node.create_client(GetPositionIK, '/compute_ik', **kw)
        self.exec_cli = ActionClient(node, ExecuteTrajectory, '/execute_trajectory', **kw)
        self._exec_handle = None

    def wait_ready(self, timeout=10.0):
        t_end = time.monotonic() + timeout
        for c in (self.plan_cli, self.cart_cli, self.scene_cli, self.ik_cli):
            if not c.wait_for_service(timeout_sec=max(0.1, t_end - time.monotonic())):
                return False
        return self.exec_cli.wait_for_server(timeout_sec=max(0.1, t_end - time.monotonic()))

    def _call(self, cli, req, timeout=None):
        fut = cli.call_async(req)
        if not _wait(fut, timeout or self.planning_time + 2.0):
            self.log.error(f'{cli.srv_name} 시간 초과')
            return None
        return fut.result()

    # ------------------------------------------------ 계획
    def _request(self, vel, acc, constraints=None):
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.group_name = self.group
        r.num_planning_attempts = 3
        r.allowed_planning_time = float(self.planning_time)
        r.max_velocity_scaling_factor = float(vel)
        r.max_acceleration_scaling_factor = float(acc)
        r.start_state.is_diff = True                       # 현재 상태에서 시작
        if constraints is not None:
            r.path_constraints = constraints
        return req

    def plan_joints(self, q, vel, acc):
        req = self._request(vel, acc)
        goal = Constraints()
        for n, v in zip(self.joint_names, q):
            goal.joint_constraints.append(JointConstraint(
                joint_name=n, position=float(v), tolerance_above=1e-3,
                tolerance_below=1e-3, weight=1.0))
        req.motion_plan_request.goal_constraints.append(goal)
        return self._plan(req)

    def plan_pose(self, pose, vel, acc, constraints=None):
        """pose: geometry_msgs/PoseStamped (tcp_link 목표). IK로 관절 목표를 만든 뒤 계획."""
        q, code = self.ik(pose)
        if code:
            return None, code
        req = self._request(vel, acc, constraints)
        goal = Constraints()
        for n, v in zip(self.joint_names, q):
            goal.joint_constraints.append(JointConstraint(
                joint_name=n, position=float(v), tolerance_above=1e-3,
                tolerance_below=1e-3, weight=1.0))
        req.motion_plan_request.goal_constraints.append(goal)
        return self._plan(req)

    def _plan(self, req):
        res = self._call(self.plan_cli, req)
        if res is None or res.motion_plan_response.error_code.val != MoveItErrorCodes.SUCCESS:
            code = None if res is None else res.motion_plan_response.error_code.val
            self.log.error(f'계획 실패(207) MoveIt 코드 {code}')
            return None, CODE_PLAN_FAIL
        return res.motion_plan_response.trajectory, CODE_OK

    def cartesian(self, waypoints, step=0.005, constraints=None, vel=0.1, acc=0.1):
        """waypoints: geometry_msgs/Pose 목록 (world 기준 tcp). fraction < 0.99면 207."""
        req = GetCartesianPath.Request()
        req.header.frame_id = WORLD
        req.group_name = self.group
        req.link_name = self.tcp_link
        req.waypoints = list(waypoints)
        req.max_step = float(step)
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.start_state.is_diff = True
        if constraints is not None:
            req.path_constraints = constraints
        res = self._call(self.cart_cli, req)
        if res is None or res.fraction < 0.99:
            frac = 'timeout' if res is None else f'{res.fraction:.2f}'
            self.log.error(f'직교 경로 실패(207) fraction={frac}')
            return None, CODE_PLAN_FAIL
        return self.scale_time(res.solution, vel, acc), CODE_OK

    @staticmethod
    def scale_time(traj, vel, acc):
        """Humble GetCartesianPath에는 속도 배율이 없어서 시간을 1/vel배 늘린다 (P05 6.2)."""
        s = max(1e-3, min(float(vel), 1.0))
        for p in traj.joint_trajectory.points:
            t = (p.time_from_start.sec + p.time_from_start.nanosec * 1e-9) / s
            p.time_from_start.sec = int(t)
            p.time_from_start.nanosec = int((t - int(t)) * 1e9)
            p.velocities = [v * s for v in p.velocities]
            p.accelerations = [a * s * s for a in p.accelerations]
        return traj

    # ------------------------------------------------ 실행
    def execute(self, traj, timeout=60.0, cancel_check=None):
        if not self.exec_cli.server_is_ready():
            return CODE_ROBOT_ERROR
        fut = self.exec_cli.send_goal_async(ExecuteTrajectory.Goal(trajectory=traj))
        if not _wait(fut, 5.0) or not fut.result().accepted:
            return CODE_ROBOT_ERROR
        self._exec_handle = fut.result()
        rfut = self._exec_handle.get_result_async()
        ev = threading.Event()
        rfut.add_done_callback(lambda _: ev.set())
        t_end = time.monotonic() + timeout
        while not ev.wait(0.05):
            if cancel_check is not None and cancel_check():
                self.cancel()
                return None                        # 취소됨
            if time.monotonic() > t_end:
                self.cancel()
                return CODE_ROBOT_ERROR
        self._exec_handle = None
        val = rfut.result().result.error_code.val
        if val != MoveItErrorCodes.SUCCESS:
            self.log.error(f'실행 실패(206) MoveIt 코드 {val}')
            return CODE_ROBOT_ERROR
        return CODE_OK

    def cancel(self):
        h = self._exec_handle
        if h is not None:
            h.cancel_goal_async()
            self._exec_handle = None

    # ------------------------------------------------ IK
    def ik(self, pose_stamped):
        req = GetPositionIK.Request()
        req.ik_request = PositionIKRequest(group_name=self.group, ik_link_name=self.tcp_link,
                                           pose_stamped=pose_stamped, avoid_collisions=True)
        req.ik_request.robot_state = RobotState(is_diff=True)
        req.ik_request.timeout.sec = 1
        res = self._call(self.ik_cli, req)
        if res is None or res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, CODE_PLAN_FAIL
        js = res.solution.joint_state
        return [js.position[list(js.name).index(n)] for n in self.joint_names], CODE_OK

    # ------------------------------------------------ 충돌 물체
    def _apply(self, scene):
        scene.is_diff = True
        return self._call(self.scene_cli, ApplyPlanningScene.Request(scene=scene), 5.0)

    def _object(self, name, pose, prim):
        o = CollisionObject(id=name, operation=CollisionObject.ADD)
        o.header.frame_id = WORLD
        o.primitives.append(prim)
        o.primitive_poses.append(pose if isinstance(pose, Pose) else pose.pose)
        return o

    def add_box(self, name, pose, size):
        prim = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])
        sc = PlanningScene()
        sc.world.collision_objects.append(self._object(name, pose, prim))
        self._apply(sc)

    def add_cylinder(self, name, pose, height, radius):
        prim = SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(height), float(radius)])
        sc = PlanningScene()
        sc.world.collision_objects.append(self._object(name, pose, prim))
        self._apply(sc)

    def attach(self, name, link=None):
        a = AttachedCollisionObject(link_name=link or self.tcp_link)
        a.object.id = name
        a.object.operation = CollisionObject.ADD
        sc = PlanningScene()
        sc.robot_state.attached_collision_objects.append(a)
        sc.robot_state.is_diff = True
        self._apply(sc)

    def detach(self, name, link=None):
        a = AttachedCollisionObject(link_name=link or self.tcp_link)
        a.object.id = name
        a.object.operation = CollisionObject.REMOVE
        sc = PlanningScene()
        sc.robot_state.attached_collision_objects.append(a)
        sc.robot_state.is_diff = True
        self._apply(sc)
