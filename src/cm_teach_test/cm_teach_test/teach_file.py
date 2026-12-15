"""teach_points.yaml 읽기·쓰기와 실행 전 검사 (ROS 없이 시험 가능)."""
import math
import os

import yaml

DEFAULT_FILE = os.path.join('src', 'cm_teach_test', 'config', 'teach_points.yaml')
STEP_KINDS = ('movej', 'movel', 'gripper', 'check', 'wait')
MAX_WAIT_S = 30.0


def find_file(path=None):
    """저장소 최상위에서 실행하면 src의 파일을, 아니면 설치된 share의 파일을 쓴다."""
    if path:
        return path
    if os.path.exists(DEFAULT_FILE):
        return DEFAULT_FILE
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('cm_teach_test'), 'config', 'teach_points.yaml')


def load(path):
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def save(path, data):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write('# cm_teach_test 교시점. points는 record_points로 기록한다 (관절 deg, TCP mm/deg)\n')
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False, default_flow_style=None)
    os.replace(tmp, path)


def step_of(item):
    """{'movej': 'HOME'} -> ('movej', 'HOME')."""
    if not isinstance(item, dict) or len(item) != 1:
        raise ValueError(f'순서 항목 형식이 잘못됐어요: {item!r}')
    (kind, arg), = item.items()
    if kind not in STEP_KINDS:
        raise ValueError(f'모르는 단계 {kind!r} (가능: {STEP_KINDS})')
    return kind, arg


def preflight(data, start_tcp=None):
    """실행 전 검사. 문제 목록을 돌려준다 (비어 있으면 통과).

    - 순서에 쓴 점이 모두 기록돼 있는지
    - 그리퍼 값 이름이 있는지
    - MoveL 한 번의 직선 거리가 max_linear_mm 이하인지 (긴 직선 이동은 MoveJ로)
    """
    problems = []
    pts = data.get('points') or {}
    grip = data.get('gripper') or {}
    max_lin = float(data.get('max_linear_mm', 250))
    prev_tcp = start_tcp
    for i, item in enumerate(data.get('sequence') or [], 1):
        try:
            kind, arg = step_of(item)
        except ValueError as e:
            problems.append(f'{i}번: {e}')
            continue
        if kind in ('movej', 'movel'):
            p = pts.get(arg)
            if not p or p.get('joints_deg') is None or p.get('tcp') is None:
                problems.append(f'{i}번 {kind} {arg}: 점이 기록되지 않았어요')
                prev_tcp = None
                continue
            if kind == 'movel' and prev_tcp is not None:
                d = math.dist(prev_tcp[:3], p['tcp'][:3])
                if d > max_lin:
                    problems.append(f'{i}번 movel {arg}: 직선 {d:.0f}mm > {max_lin:.0f}mm')
            prev_tcp = p['tcp']
        elif kind == 'wait':
            if not isinstance(arg, (int, float)) or not 0 < arg <= MAX_WAIT_S:
                problems.append(f'{i}번 wait {arg!r}: 0보다 크고 {MAX_WAIT_S:.0f}초 이하 숫자여야 해요')
        elif kind == 'gripper' and grip.get(arg) is None:
            problems.append(f'{i}번 gripper {arg}: gripper.{arg} 값이 없어요')
    if not data.get('sequence'):
        problems.append('sequence가 비어 있어요')

    # 이름이 다른데 좌표가 같은 점 (로봇을 옮기지 않고 연달아 기록한 경우)
    used = [n for n in point_names(data) if pts.get(n) and pts[n].get('tcp') is not None]
    for i, a in enumerate(used):
        for b in used[i + 1:]:
            if math.dist(pts[a]['tcp'][:3], pts[b]['tcp'][:3]) < 1.0:
                problems.append(f'{a}와 {b}의 위치가 같아요 (1mm 안). 로봇을 옮긴 뒤 기록했는지 확인하세요')
    return problems


def point_names(data):
    names = []
    for item in data.get('sequence') or []:
        try:
            kind, arg = step_of(item)
        except ValueError:
            continue
        if kind in ('movej', 'movel') and arg not in names:
            names.append(arg)
    return names


def point_ids(data):
    """순서에 나온 순서대로 점 번호 1부터 (서버 규칙: 1부터 연속)."""
    ids = {}
    for item in data.get('sequence') or []:
        kind, arg = step_of(item)
        if kind in ('movej', 'movel') and arg not in ids:
            ids[arg] = len(ids) + 1
    return ids
