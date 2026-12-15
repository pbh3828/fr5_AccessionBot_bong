"""cmd_io.py - FAIRINO ros2_cmd_server(/fairino_remote_command_service) 호출.

이전 프로젝트(kitting_motion/robot_io.py)에서 실물로 확인된 것만 가져왔다.
- 응답은 '<결과코드>,<값...>'이고 성공은 '0'
- GetActualJointPosDegree(0) -> '0,j1..j6' (deg)
- GetActualTCPPose(0)        -> '0,x,y,z,rx,ry,rz' (mm, deg)
- GetRobotMotionDone(0)      -> '0,0' 이동 중, '0,1' 완료
- MoveJ/MoveL 응답은 이동이 끝나기 전에 온다 -> wait_motion_done()으로 기다린다
- 점 번호는 1부터 연속, 같은 번호는 덮어쓴다. 서버를 다시 켜면 점이 사라진다
"""
import math
import re
import threading
import time

SERVICE_NAME = '/fairino_remote_command_service'
_VALID = re.compile(r'^[A-Za-z_][A-Za-z0-9_]*\([A-Za-z0-9,.\-]*\)$')


class CommandError(RuntimeError):
    pass


# ------------------------------------------------------------ 명령 문자열 (순수 함수)

def fmt_num(v):
    if isinstance(v, bool):
        return '1' if v else '0'
    if isinstance(v, int):
        return str(v)
    s = f'{float(v):.3f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def build(name, *args):
    cmd = f"{name}({','.join(a if isinstance(a, str) else fmt_num(a) for a in args)})"
    if not _VALID.match(cmd):
        raise CommandError(f'허용되지 않는 명령 형식: {cmd!r}')
    return cmd


def jnt_point(pid, joints_deg):
    if len(joints_deg) != 6:
        raise CommandError('관절값은 6개여야 해요')
    return build('JNTPoint', int(pid), *joints_deg)


def cart_point(pid, tcp):
    if len(tcp) != 6:
        raise CommandError('TCP 값은 x,y,z,rx,ry,rz 6개여야 해요')
    return build('CARTPoint', int(pid), *tcp)


def movej(pid, vel):
    return build('MoveJ', f'JNT{int(pid)}', float(vel), 0, 0)


def movel(pid, vel):
    # cmd_server(v3.9.7 command_server.cpp)는 MoveL도 '점,속도,tool,user' 4개를 읽는다.
    # 'MoveL(CART2,10)'처럼 2개만 보내면 서버가 Segmentation fault로 죽는다.
    return build('MoveL', f'CART{int(pid)}', float(vel), 0, 0)


def act_gripper(index=1):
    return build('ActGripper', int(index), 1)


def move_gripper(pct, index=1):
    return build('MoveGripper', int(index), int(round(max(0, min(100, pct)))))


def stop_motion():
    return build('StopMotion')


def _values(raw, count):
    parts = [p.strip() for p in (raw or '').split(',')]
    if parts[0] != '0':
        raise CommandError(f'응답 오류 {raw!r}')
    vals = [p for p in parts[1:] if p != '']
    if len(vals) != count:
        raise CommandError(f'값 {count}개를 기대했지만 {len(vals)}개: {raw!r}')
    return vals


# ------------------------------------------------------------ 서비스 호출

class CmdIO:
    """서비스를 한 번에 하나씩 부른다. 노드는 별도 스레드 executor로 돌리고 쓴다."""

    def __init__(self, node, timeout_s=10.0):
        from fairino_msgs.srv import RemoteCmdInterface
        self._Req = RemoteCmdInterface.Request
        self._node = node
        self._timeout = timeout_s
        self._lock = threading.Lock()
        self._cli = node.create_client(RemoteCmdInterface, SERVICE_NAME)

    def wait_ready(self, timeout_s=5.0):
        return self._cli.wait_for_service(timeout_sec=timeout_s)

    def call(self, cmd, log=True):
        if not _VALID.match(cmd):
            raise CommandError(f'허용되지 않는 명령 형식: {cmd!r}')
        with self._lock:
            t0 = time.time()
            fut = self._cli.call_async(self._Req(cmd_str=cmd))
            while not fut.done():
                if time.time() - t0 > self._timeout:
                    try:
                        self._cli.remove_pending_request(fut)
                    except Exception:  # noqa: BLE001
                        pass
                    raise CommandError(f'응답 시간 초과: {cmd}')
                time.sleep(0.005)
            raw = fut.result().cmd_res
        if log:
            self._node.get_logger().info(f'{cmd} -> {raw}')
        return raw

    def call_ok(self, cmd):
        raw = self.call(cmd)
        if raw.split(',')[0].strip() != '0':
            raise CommandError(f'{cmd} 실패: 응답 {raw!r}')
        return raw

    def joints_deg(self):
        return [float(v) for v in _values(self.call('GetActualJointPosDegree(0)', log=False), 6)]

    def tcp_pose(self):
        return [float(v) for v in _values(self.call('GetActualTCPPose(0)', log=False), 6)]

    def motion_done(self):
        return _values(self.call('GetRobotMotionDone(0)', log=False), 1)[0] == '1'

    def wait_motion_done(self, timeout_s=60.0, poll_s=0.1, grace_s=0.3, stable=2):
        """grace_s 뒤 완료 플래그가 stable번 연속 1이면 완료 (이전 프로젝트와 같은 방식)."""
        t0 = time.time()
        time.sleep(grace_s)
        streak = 0
        while True:
            streak = streak + 1 if self.motion_done() else 0
            if streak >= stable:
                return
            if time.time() - t0 > timeout_s:
                raise CommandError(f'이동 완료 대기 시간 초과 ({timeout_s}s)')
            time.sleep(poll_s)

    def wait_arrive(self, tcp=None, joints=None, pos_tol_mm=1.0, joint_tol_deg=0.3,
                    timeout_s=60.0, poll_s=0.1, stable=2):
        """이동 끝 신호 + 실제로 목표에 도착했는지 둘 다 볼 때까지 기다린다.

        GetRobotMotionDone 만 보면, 그리퍼 명령 직후처럼 이동이 아직 시작되지 않았을 때
        '끝남'(1)으로 읽혀 다음 명령이 줄줄이 나간다 (12-15 깔때기: 들기 중에 그리퍼가 열림).
        """
        t0 = time.time()
        streak = 0
        last = ''
        while True:
            ok = self.motion_done()
            if ok and tcp is not None:
                cur = self.tcp_pose()
                d = math.dist(cur[:3], tcp[:3])
                ok = d <= pos_tol_mm
                last = f'목표까지 {d:.1f}mm'
            if ok and joints is not None:
                cur = self.joints_deg()
                d = max(abs(a - b) for a, b in zip(cur, joints))
                ok = d <= joint_tol_deg
                last = f'관절 차이 {d:.2f}°'
            streak = streak + 1 if ok else 0
            if streak >= stable:
                return
            if time.time() - t0 > timeout_s:
                raise CommandError(f'{timeout_s:.0f}초 안에 목표에 도착하지 못했어요 ({last})')
            time.sleep(poll_s)

    def stop(self):
        try:
            self.call(stop_motion())
        except CommandError as e:
            self._node.get_logger().error(f'StopMotion 실패: {e}')
