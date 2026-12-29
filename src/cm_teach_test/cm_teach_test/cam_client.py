"""cam_client - cam_server(src/tools/cam_server.py) 에서 영상을 받아 온다 (12-29).

환경 변수 CAM_SERVER 가 있으면 rs_marker.D435 와 color_measure.Cam 이 카메라를 직접 열지 않고
이걸 쓴다. 대시보드가 카메라를 계속 보여 주는 동안에도 로봇 프로그램이 같은 영상을 쓸 수 있다.
"""
import json
import os
import urllib.request

import numpy as np


DEFAULT = 'http://127.0.0.1:8765'


def server_url():
    """CAM_SERVER 가 있으면 그것, 없으면 기본 주소에 cam_server 가 켜져 있는지 0.3초 동안 본다.
    켜져 있으면 카메라는 이미 cam_server 가 잡고 있으니 거기서 받아야 한다. CAM_SERVER=off 면 안 씀."""
    env = os.environ.get('CAM_SERVER', '').strip()
    if env.lower() in ('off', '0', 'no'):
        return ''
    if env:
        return env.rstrip('/')
    try:
        urllib.request.urlopen(f'{DEFAULT}/info', timeout=0.3).read()
        return DEFAULT
    except OSError:
        return ''


def _get(url, timeout=8.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read(), r.headers


def info(base=None):
    body, _ = _get(f'{base or server_url()}/info', timeout=3.0)
    return json.loads(body)


class RemoteCam:
    """name: 'd435' 또는 'c922'. read() 는 매번 새 프레임 (앞에 받은 것보다 새 것)."""

    def __init__(self, name, base=None):
        self.name = name
        self.base = base or server_url()
        try:
            self.info = info(self.base).get(name)
        except OSError as e:
            raise RuntimeError(f'cam_server({self.base})에 연결할 수 없어요: {e} '
                               f'(python3 src/tools/cam_server.py 를 켜거나 CAM_SERVER 를 지우세요)')
        if not self.info:
            raise RuntimeError(f'cam_server 에 {name} 카메라가 없어요')
        self.seq = 0

    def read(self):
        try:
            body, h = _get(f'{self.base}/{self.name}/raw?after={self.seq}')
        except OSError:
            return None
        self.seq = int(h['X-Seq'])
        w, hh = int(h['X-W']), int(h['X-H'])
        return np.frombuffer(body, np.uint8).reshape(hh, w, 3).copy()

    def frames(self, n):
        out = []
        tries = 0
        while len(out) < n and tries < n * 3:
            tries += 1
            f = self.read()
            if f is not None:
                out.append(f)
        if not out:
            raise RuntimeError(f'cam_server 에서 {self.name} 영상을 못 받았어요')
        return out

    def close(self):
        pass


class RemoteD435(RemoteCam):
    """rs_marker.D435 와 같은 모양: K, dist, d2c_mm, frames(n), close()."""

    def __init__(self, base=None):
        super().__init__('d435', base)
        if 'K' not in self.info:
            raise RuntimeError(f'cam_server 의 D435 가 아직 안 열렸어요 ({self.info.get("err", "")})')
        self.K = np.array(self.info['K'], float)
        self.dist = np.array(self.info['dist'], float)
        self.d2c_mm = np.array(self.info['d2c_mm'], float)
