"""상태 머신 (P04 6절, P05 2절).

작업 스레드 하나에서 위에서 아래로 돈다. ROS를 직접 부르지 않고 `io` 객체를 통해서만
바깥과 주고받는다. 그래서 시험(U-10, U-11)에서는 io 자리에 파이썬 함수 대역을 넣는다.

io가 가져야 할 메서드 (TaskManagerNode가 구현):
  robot_status() -> dict(connected, estop, error_code)
  check_nodes() -> Code                      # 각 노드 서비스가 떠 있는지 (없으면 208)
  skill(kind, slot='', amount_ml=0.0, source_ml=0.0, view_deg=0.0) -> (poured_ml, Code)
  cancel_skill(); upright()
  find_racks() -> Code; check_slot(slot) -> Code; check_funnel() -> Code
  capture(view_deg, tag) -> Code; get_reading() -> (reading, Code)
  plan(mode, target, current, cell) -> (recipe, Code)     # mode 0 = INITIAL, 1 = CORRECTION
  publish_state(sm)
"""
import datetime
import threading
from dataclasses import dataclass, field

from color_app.codes import Code


class State:
    IDLE = 'IDLE'
    SELF_CHECK = 'SELF_CHECK'
    MEASURE_TARGET = 'MEASURE_TARGET'
    PLAN = 'PLAN'
    INSERT_FUNNEL = 'INSERT_FUNNEL'
    POUR = 'POUR'
    REMOVE_FUNNEL = 'REMOVE_FUNNEL'
    STIR = 'STIR'
    MEASURE_RESULT = 'MEASURE_RESULT'
    REPORT = 'REPORT'
    RETRY = 'RETRY'
    STOPPED = 'STOPPED'
    WAIT_OPERATOR = 'WAIT_OPERATOR'


# Command.srv 상수
START, STOP, RESET, REFILL, EMPTY_MIX = range(5)
SOURCE_SLOTS = ('R', 'B', 'Y', 'W')


def split_shots(need, shot):
    """need를 shot 이상인 같은 크기로 나눈다. 5 -> [2.5, 2.5], 7 -> [2.33]*3, 1.5 -> [1.5].

    P05 2.3 예시(7mL -> 3번)에 맞추려고 개수는 내림으로 정한다.
    """
    if need <= 0:
        return []
    n = max(1, int(need // shot))
    return [round(need / n, 2)] * n


@dataclass
class RunContext:
    run_id: str = ''
    target: object = None
    result: object = None
    recipe: object = None
    target_mix_ml: dict = field(default_factory=dict)
    round: int = 0
    retries: dict = field(default_factory=dict)
    last_code: int = 0
    resume_state: str = ''
    delta_e: float = -1.0
    passed: bool = False
    fail_reason: str = ''
    pouring: bool = False


class Abort(Exception):
    """abort_event가 걸리면 io 호출 사이에서 던진다."""


class StateMachine:
    def __init__(self, io, cell, db, params, codes_table, delta_e_fn):
        self.io = io
        self.cell = cell
        self.db = db
        self.p = params                 # color.yaml dict
        self.codes = codes_table        # codes.yaml dict {int: {...}}
        self.delta_e = delta_e_fn
        self.state = State.IDLE
        self.prev_state = ''
        self.message = ''
        self.ctx = RunContext()
        self.lock = threading.Lock()
        self.start_event = threading.Event()
        self.reset_event = threading.Event()
        self.operator_event = threading.Event()
        self.abort_event = threading.Event()
        self.abort_code = Code.OK
        self.abort_msg = ''
        self.running = True
        self.handlers = {
            State.IDLE: self.s_idle,
            State.SELF_CHECK: self.s_self_check,
            State.MEASURE_TARGET: self.s_measure_target,
            State.PLAN: self.s_plan,
            State.INSERT_FUNNEL: self.s_insert_funnel,
            State.POUR: self.s_pour,
            State.REMOVE_FUNNEL: self.s_remove_funnel,
            State.STIR: self.s_stir,
            State.MEASURE_RESULT: self.s_measure_result,
            State.REPORT: self.s_report,
            State.RETRY: self.s_retry,
            State.STOPPED: self.s_stopped,
            State.WAIT_OPERATOR: self.s_wait_operator,
        }

    # ================================================= 루프
    def run(self):
        while self.running:
            state = self.state
            try:
                nxt, code = self.handlers[state]()
            except Abort:
                nxt, code = self._on_abort()
            if code != Code.OK:
                nxt, code = self.handle_code(state, code)
            self.go(nxt, code)

    def go(self, nxt, code=Code.OK, msg=None):
        with self.lock:
            self.prev_state, self.state = self.state, nxt
            self.ctx.last_code = int(code) if code else self.ctx.last_code
            if msg is not None:
                self.message = msg
            elif code:
                self.message = Code.info(code, self.codes)[1]
        if self.db is not None and nxt != self.prev_state:
            self.db.add_event(self.ctx.run_id, nxt, int(code), self.message)
        self.io.publish_state(self)

    def stop(self):
        self.running = False
        for e in (self.start_event, self.reset_event, self.operator_event):
            e.set()

    # ================================================= 코드 처리 (P05 2.4)
    def handle_code(self, state, code):
        """-> (다음 상태, 기록할 코드)."""
        code = Code(code)
        if code.group == 1:
            _, _, retries, escalate = Code.info(code, self.codes)
            n = self.ctx.retries.get(int(code), 0)
            if n < retries:
                self.ctx.retries[int(code)] = n + 1
                self.ctx.resume_state = state
                return State.RETRY, code
            code = Code(escalate)
        if code.group == 2:
            self.io.cancel_skill()
            if self.ctx.pouring and code not in (Code.DROP, Code.ESTOP):
                self.io.upright()
            self.ctx.pouring = False
            self.ctx.fail_reason = Code.info(code, self.codes)[1]
            return State.STOPPED, code
        if code.group == 3:
            return State.WAIT_OPERATOR, code
        if code == Code.INFEASIBLE:
            self.ctx.passed = False
            self.ctx.fail_reason = self.ctx.recipe.reason if self.ctx.recipe else '만들 수 없는 색'
            return State.REPORT, code
        return self.state, code         # 4xx 알림만

    def _check_abort(self):
        if self.abort_event.is_set():
            raise Abort()

    def _on_abort(self):
        self.abort_event.clear()
        code = self.abort_code
        self.io.cancel_skill()
        self.message = self.abort_msg
        self.ctx.fail_reason = self.abort_msg
        if code == Code.OK:            # 작업자 STOP
            return State.STOPPED, Code.OK
        return State.STOPPED, code

    # ================================================= 명령 (P05 2.5)
    def on_command(self, command, source=''):
        """-> (accepted, code, message)."""
        s = self.state
        if command == START:
            if s == State.IDLE:
                self.ctx = RunContext(run_id=datetime.datetime.now().strftime('%Y%m%d-%H%M'))
                self.start_event.set()
                return True, Code.OK, '시작합니다'
            if s in (State.STOPPED, State.WAIT_OPERATOR):
                return False, Code.NOT_ALLOWED, Code.info(Code.NOT_ALLOWED, self.codes)[1]
            return False, Code.BUSY, Code.info(Code.BUSY, self.codes)[1]
        if command == STOP:
            if s in (State.IDLE, State.STOPPED):
                return True, Code.OK, '이미 멈춰 있어요'
            self.abort_code, self.abort_msg = Code.OK, '작업자 정지'
            self.abort_event.set()
            return True, Code.OK, '작업자 정지'
        if command == RESET:
            if s == State.STOPPED:
                if self.io.robot_status().get('estop'):
                    return False, Code.NOT_ALLOWED, '비상정지를 먼저 풀어 주세요'
                self.reset_event.set()
                return True, Code.OK, '리셋합니다'
            return False, Code.NOT_ALLOWED, Code.info(Code.NOT_ALLOWED, self.codes)[1]
        if command in (REFILL, EMPTY_MIX):
            if s not in (State.WAIT_OPERATOR, State.IDLE):
                return False, Code.NOT_ALLOWED, Code.info(Code.NOT_ALLOWED, self.codes)[1]
            if command == REFILL:
                if source not in SOURCE_SLOTS:
                    return False, Code.NOT_ALLOWED, f'원료 이름이 잘못됐어요: {source}'
                self.cell.refill(source)
            else:
                self.cell.empty_mix()
            if s == State.WAIT_OPERATOR:
                self.operator_event.set()
            return True, Code.OK, '반영했어요'
        return False, Code.NOT_ALLOWED, '알 수 없는 명령'

    def on_estop(self):
        if self.state not in (State.IDLE, State.STOPPED):
            self.abort_code, self.abort_msg = Code.ESTOP, '비상정지'
            self.abort_event.set()

    # ================================================= 도우미
    def _skill(self, kind, slot='', **kw):
        self._check_abort()
        poured, code = self.io.skill(kind, slot, **kw)
        self._check_abort()
        return poured, code

    def _wait(self, event):
        while self.running:
            if event.wait(0.1):
                event.clear()
                return True
        return False

    def measure(self, slot, role):
        """PICK → PRESENT 0 → capture → PRESENT 180 → capture → get_reading → PLACE."""
        _, code = self._skill('PICK', slot)
        if code:
            return None, code
        self.cell.held = slot
        self.cell.save()
        tag = f'{self.ctx.run_id}_{role.lower()}{self.ctx.round}'
        for view in (0, 180):
            _, code = self._skill('PRESENT', view_deg=float(view))
            if code:
                return None, code
            self._check_abort()
            code = self.io.capture(view, tag)
            if code:
                return None, code
        reading, code = self.io.get_reading()
        if code:
            return None, code
        _, code = self._skill('PLACE', slot)
        if code:
            return None, code
        self.cell.held = ''
        self.cell.save()
        if self.db is not None:
            self.db.add_reading(self.ctx.run_id, role, self.ctx.round, 0, reading)
        return reading, Code.OK

    # ================================================= 상태 핸들러 (P04 6.1)
    def s_idle(self):
        if not self._wait(self.start_event):
            return State.IDLE, Code.OK
        if self.db is not None:
            self.db.start_run(self.ctx.run_id)
        return State.SELF_CHECK, Code.OK

    def s_self_check(self):
        st = self.io.robot_status()
        if st.get('estop'):
            return None, Code.ESTOP
        if not st.get('connected') or st.get('error_code'):
            return None, Code.ROBOT_ERROR
        code = self.io.check_nodes()
        if code:
            return None, code
        _, code = self._skill('HOME')
        if code:
            return None, code
        code = self.io.find_racks()
        if code:
            return None, code
        for slot in ('R', 'B', 'Y', 'W', 'MIX', 'TARGET'):
            code = self.io.check_slot(slot)
            if code:
                return None, code
        return State.MEASURE_TARGET, Code.OK

    def s_measure_target(self):
        reading, code = self.measure('TARGET', 'TARGET')
        if code:
            return None, code
        self.ctx.target = reading
        if self.db is not None:
            self.db.set_target(self.ctx.run_id, reading.lab)
        return State.PLAN, Code.OK

    def s_plan(self):
        mode = 0 if self.ctx.round == 0 else 1
        recipe, code = self.io.plan(mode, self.ctx.target, self.ctx.result, self.cell)
        self.ctx.recipe = recipe
        if code:
            return None, code
        code = self.cell.can_pour(list(recipe.add_ml))
        if code:
            return None, code
        # 따를 양 = 목표 누적량 − 이미 들어간 양 (RETRY에서도 맞게)
        self.ctx.target_mix_ml = {s: self.cell.mix_ml[s] + float(ml)
                                  for s, ml in zip(SOURCE_SLOTS, recipe.add_ml)}
        if self.cell.funnel_at == 'MIX':
            return State.POUR, Code.OK
        return State.INSERT_FUNNEL, Code.OK

    def s_insert_funnel(self):
        _, code = self._skill('FUNNEL_INSERT')
        if code:
            return None, code
        code = self.io.check_funnel()
        if code:
            return None, code
        self.cell.funnel_at = 'MIX'
        self.cell.save()
        return State.POUR, Code.OK

    def s_pour(self):
        for src in self.p['pour_order']:
            need = self.ctx.target_mix_ml.get(src, 0.0) - self.cell.mix_ml[src]
            if need < self.p['min_ml']:
                continue
            _, code = self._skill('PICK', src)
            if code:
                return None, code
            self.cell.held = src
            self.ctx.pouring = True
            shots = split_shots(need, self.p['shot_ml'])
            for shot in shots:
                poured, code = self._skill('POUR', src, amount_ml=shot,
                                           source_ml=self.cell.source_ml[src])
                if code:
                    return None, code
                self.cell.poured(src, poured)
                if self.db is not None:
                    self.db.add_pour(self.ctx.run_id, self.ctx.round, src, shot, poured, 1)
            self.ctx.pouring = False
            _, code = self._skill('PLACE', src)
            if code:
                return None, code
            self.cell.held = ''
            self.cell.save()
        return State.REMOVE_FUNNEL, Code.OK

    def s_remove_funnel(self):
        _, code = self._skill('FUNNEL_REMOVE')
        if code:
            return None, code
        self.cell.funnel_at = 'FUNNEL_SLOT'
        self.cell.save()
        return State.STIR, Code.OK

    def s_stir(self):
        _, code = self._skill('STIR')
        if code:
            return None, code
        return State.MEASURE_RESULT, Code.OK

    def s_measure_result(self):
        reading, code = self.measure('MIX', 'RESULT')
        if code:
            return None, code
        self.ctx.result = reading
        self.ctx.delta_e = self.delta_e(self.ctx.target.lab, reading.lab)
        if self.ctx.delta_e <= self.p['pass_delta_e']:
            self.ctx.passed = True
            return State.REPORT, Code.OK
        if self.ctx.round >= self.p['max_corrections']:
            self.ctx.passed = False
            self.ctx.fail_reason = f"보정 {self.p['max_corrections']}회 후 ΔE {self.ctx.delta_e:.1f}"
            return State.REPORT, Code.OK
        self.ctx.round += 1
        return State.PLAN, Code.OK

    def s_report(self):
        if self.db is not None:
            self.db.finish_run(self.ctx.run_id,
                               self.ctx.result.lab if self.ctx.result else None,
                               self.ctx.delta_e, self.ctx.round, self.ctx.passed,
                               self.ctx.fail_reason, self.ctx.last_code)
        self.io.publish_state(self)
        _, code = self._skill('HOME')
        if code:
            return None, code
        return State.IDLE, Code.OK

    def s_retry(self):
        return self.ctx.resume_state, Code.OK

    def s_stopped(self):
        if self.db is not None and self.ctx.run_id:
            self.db.finish_run(self.ctx.run_id, None, self.ctx.delta_e, self.ctx.round,
                               False, self.ctx.fail_reason or '정지', self.ctx.last_code)
        if not self._wait(self.reset_event):
            return State.STOPPED, Code.OK
        self.ctx.retries.clear()
        return State.IDLE, Code.OK

    def s_wait_operator(self):
        if not self._wait(self.operator_event):
            return State.WAIT_OPERATOR, Code.OK
        return State.SELF_CHECK, Code.OK
