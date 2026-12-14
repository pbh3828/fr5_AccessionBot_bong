"""FAIRINO Python SDK 호출을 모아 둔 곳 (P05 7.1, 7.2).

모든 SDK 호출은 이 파일 안에만 있다. 노드는 Fr5Sdk 메서드만 부른다.
모든 호출은 threading.Lock 하나로 순서대로 보낸다.
단위: SDK는 도·mm, 이 클래스 밖(ROS)은 라디안·m.

!! SDK 함수 이름과 인자는 버전마다 다르다. 아래 `# SDK:` 줄은 FAIRINO Python SDK
   v2.x 문서 기준으로 적었다. 설치한 SDK 버전 문서와 한 번씩 맞춰 보고,
   `ros2 run fr5_driver fr5_check` 로 실물에서 확인한다.
"""
import math
import threading

GRIPPER_INDEX = 1


class SdkError(Exception):
    def __init__(self, where, err):
        super().__init__(f'{where} 실패 (SDK 오류 {err})')
        self.err = err


def _ok(where, ret):
    """SDK는 (err, value) 또는 err를 돌려준다. err != 0 이면 예외."""
    if isinstance(ret, tuple):
        err, *rest = ret
        if err != 0:
            raise SdkError(where, err)
        return rest[0] if len(rest) == 1 else rest
    if ret != 0:
        raise SdkError(where, ret)
    return None


class Fr5Sdk:
    def __init__(self):
        self.robot = None
        self.lock = threading.Lock()

    # ------------------------------------------------ 접속
    def connect(self, ip):
        from fairino import Robot          # SDK: pip 패키지 또는 SDK 폴더를 PYTHONPATH에
        with self.lock:
            self.robot = Robot.RPC(ip)     # SDK: 접속 실패 시 예외 또는 연결 안 된 객체
        self.joints_rad()                  # 실제로 읽혀야 접속 성공으로 본다

    def close(self):
        with self.lock:
            if self.robot is not None and hasattr(self.robot, 'CloseRPC'):
                self.robot.CloseRPC()      # SDK: 버전에 따라 없을 수 있음
            self.robot = None

    @property
    def connected(self):
        return self.robot is not None

    # ------------------------------------------------ 상태
    def joints_rad(self):
        with self.lock:
            deg = _ok('GetActualJointPosDegree', self.robot.GetActualJointPosDegree(0))  # SDK
        return [math.radians(v) for v in deg[:6]]

    def status(self):
        """-> dict(connected, estop, moving, error_code)."""
        with self.lock:
            st = dict(connected=True, estop=False, moving=False, error_code=0)
            try:
                main, sub = _ok('GetRobotErrorCode', self.robot.GetRobotErrorCode())    # SDK
                st['error_code'] = int(main) * 1000 + int(sub) if main else 0
            except SdkError:
                st['connected'] = False
                return st
            # SDK: 실시간 상태 구조체. 버전에 따라 이름이 다름 (robot_state_pkg 등)
            pkg = getattr(self.robot, 'robot_state_pkg', None)
            if pkg is not None:
                st['estop'] = bool(getattr(pkg, 'EmergencyStop', 0))
                st['moving'] = not bool(getattr(pkg, 'motion_done', 1))
        return st

    # ------------------------------------------------ 서보 (궤적 실행)
    def servo_start(self):
        with self.lock:
            _ok('ServoMoveStart', self.robot.ServoMoveStart())       # SDK

    def servo_j(self, q_rad, cmd_t):
        deg = [math.degrees(v) for v in q_rad]
        with self.lock:
            # SDK v2.x: ServoJ(joint_pos, axisPos, acc, vel, cmdT, filterT, gain)
            _ok('ServoJ', self.robot.ServoJ(joint_pos=deg, axisPos=[0.0] * 4,
                                            acc=0.0, vel=0.0, cmdT=cmd_t,
                                            filterT=0.0, gain=0.0))

    def servo_end(self):
        with self.lock:
            _ok('ServoMoveEnd', self.robot.ServoMoveEnd())           # SDK

    def move_j_blend(self, q_rad_list, vel_pct):
        """exec_mode: blend 대안 (P05 7.3). TODO(M0): 서보가 불안정할 때 구현."""
        raise NotImplementedError

    def stop(self):
        with self.lock:
            _ok('StopMotion', self.robot.StopMotion())               # SDK

    def clear_error(self):
        with self.lock:
            _ok('ResetAllError', self.robot.ResetAllError())         # SDK

    # ------------------------------------------------ 그리퍼 (PGEA-100-40)
    def gripper_init(self, company=None, device=None):
        """TODO(M0): 그리퍼 회사·모델 번호는 펜던트 설정 화면의 값으로 맞춘다."""
        with self.lock:
            if company is not None:
                _ok('SetGripperConfig', self.robot.SetGripperConfig(company, device))   # SDK
            _ok('ActGripper', self.robot.ActGripper(GRIPPER_INDEX, 1))                  # SDK

    def gripper_move(self, pct, force_pct, vel_pct, max_time_ms=3000):
        with self.lock:
            # SDK v2.x: MoveGripper(index, pos, vel, force, maxtime, block, type, rotNum, rotVel, rotTorque)
            _ok('MoveGripper', self.robot.MoveGripper(GRIPPER_INDEX, int(pct), int(vel_pct),
                                                      int(force_pct), max_time_ms, 0, 0, 0, 0, 0))

    def gripper_pos_pct(self):
        with self.lock:
            ret = _ok('GetGripperCurPosition', self.robot.GetGripperCurPosition())  # SDK: (err, fault, pos)
        return float(ret[-1] if isinstance(ret, (list, tuple)) else ret)
