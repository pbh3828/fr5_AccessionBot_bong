"""U-08 ~ U-11 (P05 10절). ROS 노드를 띄우지 않고 함수 대역(FakeIo)을 쓴다."""
import os

import pytest
import yaml

from color_app.cell_state import CellState
from color_app.codes import Code
from color_app.state_machine import (EMPTY_MIX, REFILL, RESET, START, STOP, State,
                                     StateMachine, split_shots)

HERE = os.path.dirname(__file__)
CODES = {int(k): v for k, v in yaml.safe_load(open(
    os.path.join(HERE, '..', '..', 'color_bringup', 'config', 'codes.yaml'),
    encoding='utf-8')).items()}
PARAMS = dict(pour_order=['W', 'Y', 'R', 'B'], min_ml=1.0, shot_ml=2.0,
              pass_delta_e=5.0, max_corrections=1)


class FakeIo:
    def __init__(self):
        self.estop = False
        self.calls = []

    def robot_status(self):
        return dict(connected=True, estop=self.estop, error_code=0)

    def cancel_skill(self):
        self.calls.append('cancel')

    def upright(self):
        self.calls.append('upright')

    def publish_state(self, sm):
        pass


def make_sm(tmp_path):
    cell = CellState(str(tmp_path / 'cell_state.yaml'))
    return StateMachine(FakeIo(), cell, None, PARAMS, CODES, lambda a, b: 0.0)


# U-08
@pytest.mark.parametrize('need,expect', [(5, [2.5, 2.5]), (1.5, [1.5]), (7, [2.33] * 3)])
def test_split_shots(need, expect):
    assert split_shots(need, 2.0) == expect


# U-09
def test_cell_state(tmp_path):
    path = str(tmp_path / 'c.yaml')
    c = CellState(path)
    c.poured('R', 5.0)
    assert c.source_ml['R'] == 25.0 and c.mix_ml['R'] == 5.0
    c2 = CellState(path).load()
    assert c2.source_ml == c.source_ml and c2.mix_ml == c.mix_ml
    c.refill('R')
    assert c.source_ml['R'] == 30.0
    c.empty_mix()
    assert c.mix_total_ml == 0.0
    assert c.can_pour([26.0, 0, 0, 0]) == Code.LOW_SOURCE          # 30 - 26 < 5
    assert c.can_pour([5, 5, 5, 26]) == Code.LOW_SOURCE
    c.mix_ml['W'] = 30.0
    assert c.can_pour([5, 5, 1, 0]) == Code.MIX_FULL               # 30 + 11 > 40
    assert c.can_pour([2, 2, 0, 0]) == Code.OK


# U-10
def test_handle_code_retry_then_escalate(tmp_path):
    sm = make_sm(tmp_path)
    assert sm.handle_code(State.POUR, Code.EMPTY_GRASP) == (State.RETRY, Code.EMPTY_GRASP)
    assert sm.handle_code(State.POUR, Code.EMPTY_GRASP) == (State.RETRY, Code.EMPTY_GRASP)
    nxt, code = sm.handle_code(State.POUR, Code.EMPTY_GRASP)
    assert (nxt, code) == (State.STOPPED, Code.GRASP_FAIL)
    assert sm.ctx.resume_state == State.POUR


def test_handle_code_groups(tmp_path):
    sm = make_sm(tmp_path)
    assert sm.handle_code(State.PLAN, Code.LOW_SOURCE)[0] == State.WAIT_OPERATOR
    assert sm.handle_code(State.PLAN, Code.INFEASIBLE)[0] == State.REPORT
    sm.ctx.pouring = True
    assert sm.handle_code(State.POUR, Code.PLAN_FAIL)[0] == State.STOPPED
    assert 'upright' in sm.io.calls
    sm.io.calls.clear()
    sm.ctx.pouring = True
    sm.handle_code(State.POUR, Code.DROP)
    assert 'upright' not in sm.io.calls                            # 201은 세우지 않음


# U-11
def test_on_command(tmp_path):
    sm = make_sm(tmp_path)
    assert sm.on_command(START)[:2] == (True, Code.OK)
    assert sm.on_command(RESET)[1] == Code.NOT_ALLOWED             # IDLE에서 RESET
    sm.state = State.POUR
    assert sm.on_command(START)[1] == Code.BUSY
    assert sm.on_command(REFILL, 'R')[1] == Code.NOT_ALLOWED
    assert sm.on_command(STOP)[0] and sm.abort_event.is_set()
    sm.state = State.STOPPED
    assert sm.on_command(START)[1] == Code.NOT_ALLOWED
    sm.io.estop = True
    assert sm.on_command(RESET)[1] == Code.NOT_ALLOWED
    sm.io.estop = False
    assert sm.on_command(RESET)[:2] == (True, Code.OK)
    sm.state = State.WAIT_OPERATOR
    assert sm.on_command(REFILL, 'B')[:2] == (True, Code.OK)
    assert sm.on_command(EMPTY_MIX)[:2] == (True, Code.OK)
    assert sm.on_command(REFILL, 'X')[1] == Code.NOT_ALLOWED
