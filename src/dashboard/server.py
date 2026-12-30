#!/usr/bin/env python3
"""조색 로봇 디지털 트윈 대시보드 서버 (12-29). 표준 라이브러리만 쓴다 (pip 설치 없음).

저장소 최상위에서:
    bash src/dashboard/run_dashboard.sh          # cam_server + 대시보드 같이
    # 또는 따로
    python3 src/tools/cam_server.py &
    python3 src/dashboard/server.py --port 8000
브라우저: http://127.0.0.1:8000

읽는 것 (로봇에 직접 명령은 안 보냄. '로봇 실행' 버튼만 cycle 을 띄움 → data/cycle_run.log):
  관절·TCP     cmd_server 에 GetActualJointPosDegree / GetActualTCPPose (5번/초)
  진행 상태    data/status.json (cycle 이 단계마다 씀)
  튜브 양      data/color/tubes.json
  측정 기록    data/color/measure_YYYYMMDD.csv
  물건 자리    src/cm_teach_test/config/*_points.yaml
  시연 색 목표  src/dashboard/demo_colors.yaml
  카메라        cam_server (브라우저가 직접 /d435.mjpg, /c922.mjpg 를 봄)
"""
import argparse
import csv
import glob
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import yaml

from twin import Twin

HERE = os.path.dirname(os.path.abspath(__file__))
STATIC = os.path.join(HERE, 'static')
CFG = 'src/cm_teach_test/config'
GRIP_SIDE_MM = 148.0     # 옆으로 잡는 튜브: 플랜지 → 손가락 가운데 (pour_points.yaml pour.grip_mm)
GRIP_TOP_MM = 155.0      # 위에서 잡는 것: 플랜지 → 손가락 끝 (TCP, fr5_bootcamp_project)


# ---------------------------------------------------------------- 관절 읽기 (ROS)

class JointPoller(threading.Thread):
    """관절·TCP·그리퍼 위치를 읽고, 트윈(물건 잡기/놓기)을 같이 갱신한다."""

    def __init__(self, hz=5.0):
        super().__init__(daemon=True)
        self.hz = hz
        self.lock = threading.Lock()
        self.joints = None
        self.tcp = None
        self.grip_pct = None
        self.grip_err = ''
        self.t = 0.0
        self.err = '시작 중'
        self.twin = Twin(scene())
        self.io = None

    def stop_motion(self):
        """로봇 지금 동작 멈춤 (cmd_server StopMotion). E-STOP 이 아님."""
        if self.io is None:
            return False, 'cmd_server 연결 전이라 StopMotion 을 못 보냈어요'
        try:
            raw = self.io.call('StopMotion()')
            return raw.split(',')[0].strip() == '0', f'StopMotion 응답 {raw}'
        except Exception as e:  # noqa: BLE001
            return False, f'StopMotion 실패: {e}'

    def twin_snapshot(self):
        with self.lock:
            snap = self.twin.snapshot()
        snap['grip']['err'] = self.grip_err
        return snap

    def twin_reset(self):
        with self.lock:
            self.twin.reset()

    def tick_twin(self):
        st = read_json('data/status.json', {}) or {}
        with self.lock:
            self.twin.update(self.tcp, self.grip_pct, st)

    def snapshot(self):
        with self.lock:
            age = time.time() - self.t if self.t else None
            return dict(joints_deg=self.joints, tcp=self.tcp, age_s=age, grip_pct=self.grip_pct,
                        ok=age is not None and age < 2.0, err=self.err)

    def run(self):
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from cm_teach_test.cmd_io import CmdIO, CommandError
        except ImportError as e:
            self.err = f'ROS 없음 ({e}). source install/setup.bash 하고 켜세요'
            return
        rclpy.init()
        node = rclpy.create_node('color_dashboard')
        ex = SingleThreadedExecutor()
        ex.add_node(node)
        threading.Thread(target=ex.spin, daemon=True).start()
        io = CmdIO(node, timeout_s=3.0)
        self.io = io
        while True:
            if not io.wait_ready(2.0):
                self.err = 'cmd_server 를 기다리는 중'
                continue
            try:
                j = io.joints_deg()
                p = io.tcp_pose()
                g = None
                try:   # 응답: 0,fault,위치% (fr5_bootcamp robot_io.parse_gripper_position)
                    parts = [x.strip() for x in io.call('GetGripperCurPosition(0)', log=False).split(',')]
                    if parts[0] == '0' and len(parts) >= 3 and int(float(parts[1])) == 0:
                        g = float(parts[2])
                        self.grip_err = ''
                    else:
                        self.grip_err = f'그리퍼 응답 {",".join(parts)}'
                except (CommandError, ValueError) as e:
                    self.grip_err = f'그리퍼 못 읽음: {e}'
                with self.lock:
                    self.joints, self.tcp, self.t, self.err = j, p, time.time(), ''
                    self.grip_pct = g
                self.tick_twin()
            except (CommandError, Exception) as e:  # noqa: BLE001
                self.err = str(e)
                time.sleep(1.0)
            time.sleep(1.0 / self.hz)


# ---------------------------------------------------------------- 물건 자리 (yaml → mm)

def rot(rx, ry, rz):
    """FAIRINO rx,ry,rz (deg) → 3x3 (R = Rz·Ry·Rx)."""
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    return [[cc * cb, cc * sb * sa - sc * ca, cc * sb * ca + sc * sa],
            [sc * cb, sc * sb * sa + cc * ca, sc * sb * ca - cc * sa],
            [-sb, cb * sa, cb * ca]]


def along_tool(tcp, mm):
    """플랜지 자세 tcp 에서 공구 z 방향으로 mm 앞의 점."""
    R = rot(*tcp[3:6])
    return [tcp[0] + R[0][2] * mm, tcp[1] + R[1][2] * mm, tcp[2] + R[2][2] * mm]


def load_yaml(name):
    try:
        with open(os.path.join(CFG, name), encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except OSError:
        return {}


def scene():
    """3D 트윈에 놓을 물건. pick/drop 은 그 물건을 잡을 때·놓을 때의 플랜지 위치 (따라가기 판단용)."""
    pour = load_yaml('pour_points.yaml')
    teach = load_yaml('teach_points.yaml')
    fun = load_yaml('funnel_points.yaml')
    stir = load_yaml('stir_points.yaml')
    cap = load_yaml('cap_points.yaml')
    out = dict(tubes={}, objects={})
    pts = pour.get('points') or {}
    for src, s in (pour.get('sources') or {'W': {'points': 'CM_PICK'}}).items():
        g = (pts.get(f'{s["points"]}_GRASP') or {}).get('tcp')
        if g:
            out['tubes'][src] = dict(grip=along_tool(g, GRIP_SIDE_MM), flange=g[:3], name=s.get('name', src))
    tp = teach.get('points') or {}
    mix = (tp.get('CM_PLACE_DOWN') or {}).get('tcp')
    if mix:
        out['mix'] = dict(grip=along_tool(mix, GRIP_SIDE_MM), flange=mix[:3])

    def obj(data, home_key, dest_key):
        p = data.get('points') or {}
        h = (p.get(home_key) or {}).get('tcp')
        d = (p.get(dest_key) or {}).get('tcp')
        if not h or not d:
            return None
        return dict(home=along_tool(h, GRIP_TOP_MM), dest=along_tool(d, GRIP_TOP_MM),
                    home_flange=h[:3], dest_flange=d[:3])

    fp = fun.get('points') or {}
    o = obj(fun, 'CM_FUNNEL_RETURN_DOWN' if 'CM_FUNNEL_RETURN_DOWN' in fp else 'CM_FUNNEL_GRASP', 'CM_FUNNEL_PLACE_DOWN')
    if o:
        out['objects']['funnel'] = o
    o = obj(stir, 'CM_STIR_GRASP', 'CM_STIR_PLACE_DOWN')
    if o:
        out['objects']['rod'] = o
    o = obj(cap, 'CM_CAP_GRASP', 'CM_CAP_PLACE_DOWN')
    if o:
        out['objects']['cap'] = o
    # 튜브 랙 2개: 색소·물 튜브 랙, MIX·깔때기 랙 (구멍 = 꽂힌 자리 xy, 바닥 = 튜브 바닥 높이)
    # row: 꽂힌 줄 (0 = 로봇 쪽 줄, 1 = 가운데, 2 = 먼 줄). 12-30: 두 랙 모두 로봇 쪽 줄 (MIX·깔때기는 그 줄 양 끝)
    TUBE_BELOW = 85.0     # 잡는 점 → 랙 바닥. 튜브가 랙 위로 30mm 나옴(12-29 잼), 잡는 점은 튜브 위에서 15mm → 랙 윗판 = 잡는 점 -15
    racks = []
    src_pts = [t['grip'] for t in out['tubes'].values()]
    if src_pts:
        racks.append(dict(name='색소·물 랙', row=0, holes=[p_[:2] for p_ in src_pts],
                          bottom=min(p_[2] for p_ in src_pts) - TUBE_BELOW))
    mix_holes = []
    if out.get('mix'):
        mix_holes.append(out['mix']['grip'])
    if 'funnel' in out['objects']:
        mix_holes.append(out['objects']['funnel']['home'])
    if out.get('mix'):
        racks.append(dict(name='MIX·깔때기 랙', row=0, holes=[p_[:2] for p_ in mix_holes], bottom=out['mix']['grip'][2] - TUBE_BELOW))
    out['racks'] = racks
    return out


# ---------------------------------------------------------------- 상태 모으기

def read_json(path, default=None):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def recent_measures(n=8):
    files = sorted(glob.glob('data/color/measure_*.csv'))
    rows = []
    for fpath in files[-2:]:
        try:
            with open(fpath, newline='', encoding='utf-8') as f:
                rows += list(csv.DictReader(f))
        except OSError:
            pass
    out = []
    for r in rows[-n:]:
        try:
            out.append(dict(time=r['time'], label=r['label'],
                            rgb=[float(r['R']), float(r['G']), float(r['B'])],
                            A=[float(r['A_R']), float(r['A_G']), float(r['A_B'])]))
        except (KeyError, ValueError):
            pass
    return out


def demo_colors():
    try:
        with open(os.path.join(HERE, 'demo_colors.yaml'), encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except OSError:
        return {}


TUBES = 'data/color/tubes.json'


def set_tubes(q):
    """대시보드에서 튜브 남은 양 고치기. 준 색만 바꾸고 나머지는 그대로."""
    t = read_json(TUBES, {}) or {}
    changed = {}
    for k in ('R', 'B', 'Y', 'W'):
        v = (q.get(k) or [''])[0].strip()
        if v == '':
            continue
        f = float(v)
        if not 0 <= f <= 50:
            raise ValueError(f'{k} 는 0~50mL 로 적어 주세요')
        t[k] = changed[k] = round(f, 2)
    if not changed:
        raise ValueError('바꿀 값이 없어요')
    os.makedirs(os.path.dirname(TUBES), exist_ok=True)
    with open(TUBES + '.tmp', 'w') as f_:
        json.dump(t, f_, indent=1)
    os.replace(TUBES + '.tmp', TUBES)
    return dict(ok=True, tubes=t, changed=changed)


PICKS = 'data/color/picks.json'
RUN_LOG = 'data/cycle_run.log'
CYCLE_STEPS = ['water', 'blank', 'funnel', 'pour', 'funnel_off', 'stir', 'measure', 'fix', 'cap']
RE_POUR = re.compile(r'^([RBY]=\d+(\.\d+)?(:\d+(\.\d+)?)?)(,[RBY]=\d+(\.\d+)?(:\d+(\.\d+)?)?)*$')
RE_TARGET = re.compile(r'^\d+(\.\d+)?,\d+(\.\d+)?,\d+(\.\d+)?$')
RE_LABEL = re.compile(r'^[A-Za-z][A-Za-z0-9_-]{0,23}$')


class CycleRunner:
    """대시보드 버튼으로 cycle 을 돌린다. 한 번에 하나만. 출력은 data/cycle_run.log.
    멈춤은 Ctrl+C 와 같음(다음 동작을 안 보냄). 지금 하고 있는 로봇 동작까지 멈추진 않으니 진짜 비상은 E-STOP."""

    def __init__(self):
        self.proc = None
        self.cmd = ''
        self.started = 0.0
        self.lock = threading.Lock()

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, q):
        g = lambda k: (q.get(k) or [''])[0].strip()  # noqa: E731
        steps, pour, target, label = g('steps') or 'all', g('pour'), g('target'), g('label')
        dry = g('dry_run') in ('1', 'true')
        if steps != 'all' and not all(x in CYCLE_STEPS for x in steps.split(',')):
            raise ValueError('steps 가 이상해요')
        if pour and not RE_POUR.match(pour):
            raise ValueError('pour 가 이상해요 (예: B=4,Y=4)')
        if target and not RE_TARGET.match(target):
            raise ValueError('target 이 이상해요')
        if not RE_LABEL.match(label):
            raise ValueError('label 은 영문으로 시작 (예: G, P1805)')
        with self.lock:
            if self.running():
                raise ValueError('이미 사이클이 돌고 있어요')
            # 값마다 작은따옴표: ROS 가 'Y' 같은 걸 true 로 읽지 않게
            cmd = ['ros2', 'run', 'cm_teach_test', 'cycle', '--ros-args', '-p', f"steps:='{steps}'",
                   '-p', f"label:='{label}'"]
            if pour:
                cmd += ['-p', f"pour:='{pour}'"]
            if target:
                cmd += ['-p', f"target:='{target}'"]
            if dry:
                cmd += ['-p', 'dry_run:=true']
            os.makedirs('data', exist_ok=True)
            log = open(RUN_LOG, 'w', encoding='utf-8')
            log.write('$ ' + ' '.join(cmd) + '\n')
            log.flush()
            env = dict(os.environ, PYTHONUNBUFFERED='1')
            self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT,
                                         text=True, start_new_session=True, env=env)
            log.close()
            try:   # cycle 이 묻는 'MOVE 입력' 에 답 (브라우저에서 이미 MOVE 를 쳤음)
                self.proc.stdin.write('MOVE\n')
                self.proc.stdin.close()
            except (BrokenPipeError, OSError):
                pass
            self.cmd = ' '.join(cmd)
            self.started = time.time()
            return dict(ok=True, cmd=self.cmd)

    def stop(self):
        with self.lock:
            if not self.running():
                return dict(ok=False, msg='돌고 있는 사이클이 없어요')
            pg = os.getpgid(self.proc.pid)
            os.killpg(pg, signal.SIGINT)
            proc = self.proc

        def later():
            time.sleep(6)
            if proc.poll() is None:
                os.killpg(pg, signal.SIGTERM)
        threading.Thread(target=later, daemon=True).start()
        return dict(ok=True, msg='멈춤 신호를 보냈어요 (Ctrl+C 와 같음)')

    def info(self):
        tail = []
        try:
            with open(RUN_LOG, encoding='utf-8', errors='replace') as f:
                tail = f.read().splitlines()[-80:]
        except OSError:
            pass
        rc = None if self.proc is None else self.proc.poll()
        return dict(running=self.running(), cmd=self.cmd, started=self.started, rc=rc, tail=tail)


def save_pick(q):
    """색상환에서 고른 색 저장 (label 로 찾음). target_a = 로봇이 만들 수 있는 가장 가까운 색의 A."""
    g = lambda k: (q.get(k) or [''])[0]  # noqa: E731
    label = ''.join(c for c in g('label') if c.isalnum() or c in '_-')[:24]
    if not label:
        raise ValueError('label')
    nums = lambda k: [round(float(v), 4) for v in g(k).split(',')]  # noqa: E731
    picks = read_json(PICKS, {}) or {}
    picks[label] = dict(name='고른 색', pour=g('pour')[:60], target_a=nums('a'), pick_a=nums('pick'),
                        time=time.strftime('%Y-%m-%d %H:%M:%S'))
    os.makedirs(os.path.dirname(PICKS), exist_ok=True)
    with open(PICKS + '.tmp', 'w', encoding='utf-8') as f:
        json.dump(picks, f, ensure_ascii=False, indent=1)
    os.replace(PICKS + '.tmp', PICKS)
    return picks[label]


def latest_look():
    files = glob.glob('data/look/*.png')
    return os.path.basename(max(files, key=os.path.getmtime)) if files else None


class State:
    def __init__(self, poller):
        self.poller = poller
        self.runner = CycleRunner()
        self._scene = None
        self._scene_t = 0

    def scene(self):
        if self._scene is None or time.time() - self._scene_t > 10:
            self._scene, self._scene_t = scene(), time.time()
        return self._scene

    def get(self):
        st = read_json('data/status.json', {}) or {}
        model = read_json('data/color/color_model.json', {}) or {}
        return dict(time=time.time(), robot=self.poller.snapshot(), status=st,
                    tubes=read_json('data/color/tubes.json', {}) or {},
                    blank=read_json('data/color/blank.json', {}) or {},
                    model=dict(K=model.get('K'), base_ml=model.get('base_ml'), blank=model.get('blank'),
                               dyes=model.get('dyes')),
                    measures=recent_measures(), demo=demo_colors(), picks=read_json(PICKS, {}) or {}, run=self.runner.info(),
                    twin=self.poller.twin_snapshot(),
                    look=latest_look())


# ---------------------------------------------------------------- HTTP

TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
         '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.png': 'image/png',
         '.jpg': 'image/jpeg', '.urdf': 'application/xml', '.stl': 'model/stl', '.STL': 'model/stl'}


def make_handler(state):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _file(self, path):
            path = os.path.realpath(path)
            ok_roots = [os.path.realpath(STATIC), os.path.realpath('data/look')]
            if not any(path.startswith(r + os.sep) for r in ok_roots) or not os.path.isfile(path):
                return self._send(404, b'not found', 'text/plain')
            with open(path, 'rb') as f:
                body = f.read()
            return self._send(200, body, TYPES.get(os.path.splitext(path)[1], 'application/octet-stream'))

        def do_GET(self):  # noqa: N802
            p = urlparse(self.path).path
            try:
                if p in ('/', '/index.html'):
                    return self._file(os.path.join(STATIC, 'index.html'))
                if p == '/api/state':
                    return self._send(200, json.dumps(state.get(), ensure_ascii=False).encode(), 'application/json')
                if p == '/api/scene':
                    return self._send(200, json.dumps(state.scene(), ensure_ascii=False).encode(), 'application/json')
                if p == '/api/pick':
                    try:
                        r = save_pick(parse_qs(urlparse(self.path).query))
                    except (ValueError, TypeError):
                        return self._send(400, b'bad pick', 'text/plain')
                    return self._send(200, json.dumps(r, ensure_ascii=False).encode(), 'application/json')
                if p in ('/api/run', '/api/stop'):
                    return self._send(405, b'POST only', 'text/plain')
                if p.startswith('/look/'):
                    return self._file(os.path.join('data/look', os.path.basename(p)))
                return self._file(os.path.join(STATIC, p.lstrip('/')))
            except (BrokenPipeError, ConnectionResetError):
                return None
        def do_POST(self):  # noqa: N802
            p = urlparse(self.path).path
            n = int(self.headers.get('Content-Length') or 0)
            body = self.rfile.read(min(n, 4096)).decode('utf-8', 'replace')
            # 다른 사이트가 몰래 누르지 못하게: 같은 주소에서 온 요청만
            origin = self.headers.get('Origin') or ''
            host = self.headers.get('Host') or ''
            if origin and urlparse(origin).netloc != host:
                return self._send(403, b'origin', 'text/plain')
            try:
                if p == '/api/run':
                    r = state.runner.start(parse_qs(body))
                elif p == '/api/stop':
                    r = state.runner.stop()
                elif p == '/api/estop':
                    # 1) 사이클·하위 프로그램에 Ctrl+C (하위 프로그램도 멈출 때 StopMotion 을 보냄)  2) 바로 StopMotion
                    r1 = state.runner.stop() if state.runner.running() else dict(ok=True, msg='돌던 사이클 없음')
                    ok, msg = state.poller.stop_motion()
                    r = dict(ok=ok, msg=f'{msg} · {r1["msg"]}')
                elif p == '/api/tubes':
                    r = set_tubes(parse_qs(body))
                elif p == '/api/twin_reset':
                    state.poller.twin_reset()
                    r = dict(ok=True)
                else:
                    return self._send(404, b'not found', 'text/plain')
                return self._send(200, json.dumps(r, ensure_ascii=False).encode(), 'application/json')
            except ValueError as e:
                return self._send(400, json.dumps(dict(ok=False, msg=str(e)), ensure_ascii=False).encode(),
                                  'application/json')
            except OSError as e:
                return self._send(500, json.dumps(dict(ok=False, msg=f'실행 실패: {e}'), ensure_ascii=False).encode(),
                                  'application/json')
    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8000)
    ap.add_argument('--host', default='127.0.0.1', help='다른 PC 에서 볼 때만 0.0.0.0')
    ap.add_argument('--hz', type=float, default=5.0, help='관절 읽는 횟수/초')
    ap.add_argument('--no-ros', action='store_true', help='관절을 안 읽음 (화면만 시험)')
    a = ap.parse_args()
    if not os.path.isdir(CFG):
        raise SystemExit('저장소 최상위 폴더에서 실행하세요 (src/cm_teach_test/config 가 안 보여요)')
    poller = JointPoller(a.hz)
    if a.no_ros:
        poller.err = '--no-ros'
        poller.grip_err = '--no-ros'

        def fb():
            while True:
                poller.tick_twin()
                time.sleep(0.5)
        threading.Thread(target=fb, daemon=True).start()
    else:
        poller.start()
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(State(poller)))
    srv.daemon_threads = True
    print(f'대시보드 http://{a.host}:{a.port}', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
