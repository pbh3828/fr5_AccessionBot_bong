"""결과 코드 (P04-1 6절). 코드 번호는 이 상수로만 쓴다."""
from enum import IntEnum

from color_bringup import config


class Code(IntEnum):
    OK = 0
    RETAKE = 101
    EMPTY_GRASP = 102
    FUNNEL_NOT_SEATED = 104
    NOT_FOUND = 105
    DROP = 201
    FUNNEL_FAIL = 202
    RACK_MOVED = 203
    GRASP_FAIL = 204
    CHECK_FAIL = 205
    ROBOT_ERROR = 206
    PLAN_FAIL = 207
    CONFIG_MISSING = 208
    NO_RESPONSE = 209
    ESTOP = 210
    LOW_SOURCE = 301
    MIX_FULL = 302
    BUSY = 401
    INFEASIBLE = 402
    NOT_ALLOWED = 403

    @property
    def group(self):
        """1, 2, 3, 4 (백의 자리). OK는 0."""
        return int(self) // 100

    @classmethod
    def info(cls, code, table=None):
        """-> (이름, 메시지, 재시도 횟수, 실패 시 코드). table은 codes.yaml dict."""
        table = table if table is not None else _table()
        e = table.get(int(code), {})
        return (e.get('name', cls(code).name), e.get('message', ''),
                int(e.get('retries', 0)), e.get('escalate'))


_cache = None


def _table():
    global _cache
    if _cache is None:
        _cache = {int(k): v for k, v in config.load('codes.yaml').items()}
    return _cache


def load_table(config_dir):
    return {int(k): v for k, v in config.load('codes.yaml', config_dir).items()}
