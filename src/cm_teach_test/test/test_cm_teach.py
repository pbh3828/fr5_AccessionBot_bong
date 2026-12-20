import pytest

from cm_teach_test import cmd_io as c
from cm_teach_test import teach_file
from cm_teach_test.pick_place_test import plan_commands


def test_command_strings():
    # 이전 프로젝트(kitting_motion/robot_io.py)와 같은 형식
    assert c.jnt_point(1, [0, -90.5, 90, 0, 90, 0.1234]) == 'JNTPoint(1,0,-90.5,90,0,90,0.123)'
    assert c.cart_point(2, [-688.7, -53.2, 213.7, 180, 0, 90]) == 'CARTPoint(2,-688.7,-53.2,213.7,180,0,90)'
    assert c.movej(1, 10) == 'MoveJ(JNT1,10,0,0)'
    assert c.movel(3, 10) == 'MoveL(CART3,10,0,0)'
    assert c.move_gripper(65) == 'MoveGripper(1,65)'
    assert c.act_gripper() == 'ActGripper(1,1)'
    with pytest.raises(c.CommandError):
        c.build('MoveJ', 'JNT1;rm')


def _data(**pts):
    return {
        'gripper': {'open': 100, 'grasp': 65},
        'max_linear_mm': 250,
        'points': pts,
        'sequence': [{'movej': 'A'}, {'gripper': 'open'}, {'movel': 'B'},
                     {'gripper': 'grasp'}, {'check': '확인'}, {'movel': 'A'}],
    }


P_A = {'joints_deg': [0] * 6, 'tcp': [0, 0, 300, 180, 0, 0]}
P_B = {'joints_deg': [1] * 6, 'tcp': [0, 0, 200, 180, 0, 0]}


def test_preflight_ok_and_ids():
    d = _data(A=P_A, B=P_B)
    assert teach_file.preflight(d) == []
    assert teach_file.point_ids(d) == {'A': 1, 'B': 2}
    setup, steps = plan_commands(d, teach_file.point_ids(d), 10)
    assert setup[0] == 'ActGripper(1,1)' and len(setup) == 5
    assert [s[2] for s in steps] == ['MoveJ(JNT1,10,0,0)', 'MoveGripper(1,100)', 'MoveL(CART2,10,0,0)',
                                     'MoveGripper(1,65)', None, 'MoveL(CART1,10,0,0)']


def test_preflight_missing_and_long_line():
    assert any('기록되지' in p for p in teach_file.preflight(_data(A=P_A, B={'joints_deg': None, 'tcp': None})))
    far = {'joints_deg': [1] * 6, 'tcp': [400, 0, 300, 180, 0, 0]}
    assert any('직선' in p for p in teach_file.preflight(_data(A=P_A, B=far)))


def test_preflight_same_points():
    probs = teach_file.preflight(_data(A=P_A, B=dict(P_A)))
    assert any('위치가 같아요' in p for p in probs)


def test_template_file_parses():
    import os
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'teach_points.yaml')
    d = teach_file.load(path)
    probs = teach_file.preflight(d)
    assert all('기록되지' in p for p in probs), probs   # 찍은 점이 있으면 문제 없음, 없으면 '기록되지 않음'만


def test_wait_arrive_ignores_early_done_flag():
    """이동 끝 신호가 먼저 1이어도, 실제로 도착할 때까지 기다린다 (12-15 깔때기 문제)."""
    io = c.CmdIO.__new__(c.CmdIO)
    poses = iter([[0, 0, 300]] * 3 + [[0, 0, 250]] * 3 + [[0, 0, 200.4]] * 10)
    io.motion_done = lambda: True                        # 처음부터 '끝남'으로 읽히는 상황
    io.tcp_pose = lambda: next(poses) + [180, 0, 0]
    io.wait_arrive(tcp=[0, 0, 200, 180, 0, 0], poll_s=0.0)
    assert next(poses)[2] == 200.4                       # 200.4 에 도착한 뒤에야 끝남


def test_wait_arrive_timeout():
    io = c.CmdIO.__new__(c.CmdIO)
    io.motion_done = lambda: True
    io.tcp_pose = lambda: [0, 0, 300, 180, 0, 0]
    with pytest.raises(c.CommandError):
        io.wait_arrive(tcp=[0, 0, 200, 180, 0, 0], timeout_s=0.05, poll_s=0.01)
