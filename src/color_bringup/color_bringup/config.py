"""설정 파일 읽기 (모든 노드 공용).

P05 1.2는 YAML을 ROS 파라미터로 넘기도록 했지만, ROS 파라미터 YAML은 null 값과
중첩 리스트([[px, mL], ...])를 받지 못한다. 그래서 노드는 `config_dir` 파라미터
하나만 받고, 이 모듈로 YAML을 직접 읽는다. null 검사(208)도 여기서 한다.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory


def default_config_dir():
    """설치된 color_bringup/config 경로 (--symlink-install이면 src를 가리킨다)."""
    return os.path.join(get_package_share_directory('color_bringup'), 'config')


def default_data_dir():
    """실행 중 생기는 파일 위치. COLORBOT_DATA가 없으면 현재 폴더의 data/."""
    return os.environ.get('COLORBOT_DATA', os.path.join(os.getcwd(), 'data'))


def load(name, config_dir=None):
    path = os.path.join(config_dir or default_config_dir(), name)
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def get(cfg, dotted):
    """'racks.a.top_z_mm' 같은 점 경로로 값을 꺼낸다. 없으면 None."""
    cur = cfg
    for key in dotted.split('.'):
        if not isinstance(cur, dict) or key not in cur:
            return None
        cur = cur[key]
    return cur


def missing(cfg, keys):
    """keys 중 값이 null(또는 없음)인 것의 목록. 비어 있으면 통과."""
    return [k for k in keys if get(cfg, k) is None]
