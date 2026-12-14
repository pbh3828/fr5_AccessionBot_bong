"""동작 스킬 (P05 6.3). 스킬은 단계 목록이고 단계마다 feedback stage를 바꾼다.

지금 구현된 것: HOME (M0).
나머지는 단계 순서만 적어 두었고, 해당 마일스톤에서 채운다. 구현 전에는 207을 돌려준다
(가짜 성공을 돌려주지 않는다 — P04 1.2 "가짜 노드 없음").
"""
import math

CODE_OK, CODE_PLAN_FAIL, CODE_CONFIG_MISSING = 0, 207, 208


class Cancelled(Exception):
    pass


class Skills:
    def __init__(self, node, moveit, robot_cfg, cell_cfg, pour_table):
        self.node = node
        self.log = node.get_logger()
        self.mv = moveit
        self.r = robot_cfg
        self.c = cell_cfg
        self.pour_table = pour_table

    # ------------------------------------------------ 공용
    def _speed(self, scale, liquid=False):
        if liquid:
            return self.r['liquid_vel_scale'], self.r['liquid_acc_scale']
        if scale and scale > 0:
            return scale, scale
        return self.r['vel_scale'], self.r['acc_scale']

    def _exec(self, traj, gh):
        code = self.mv.execute(traj, cancel_check=lambda: gh.is_cancel_requested)
        if code is None:
            raise Cancelled()
        return code

    def run(self, goal, gh, feedback):
        name = {0: 'home', 1: 'pick', 2: 'place', 3: 'pour', 4: 'funnel_insert',
                5: 'funnel_remove', 6: 'stir', 7: 'present'}.get(goal.skill)
        if name is None:
            return CODE_PLAN_FAIL, 0.0
        return getattr(self, name)(goal, gh, feedback)

    # ------------------------------------------------ HOME (M0)
    def home(self, goal, gh, feedback):
        q_deg = self.c.get('home_joints_deg')
        if q_deg is None:
            self.log.error('cell.yaml home_joints_deg가 비어 있어요(208)')
            return CODE_CONFIG_MISSING, 0.0
        feedback('move', 0.1)
        vel, acc = self._speed(goal.speed_scale)
        traj, code = self.mv.plan_joints([math.radians(v) for v in q_deg], vel, acc)
        if code:
            return code, 0.0
        code = self._exec(traj, gh)
        feedback('return', 1.0)
        return code, 0.0

    # ------------------------------------------------ 이후 마일스톤
    def _todo(self, what, milestone):
        self.log.error(f'{what}: 아직 구현 안 됨 ({milestone})')
        return CODE_PLAN_FAIL, 0.0

    def pick(self, goal, gh, feedback):
        # 그리퍼 열기 -> 슬롯 위 approach_mm (tcp 수직) -> 직교 하강 -> 잡기 -> 벌림 확인(102)
        # -> 원기둥 attach -> 직교 상승
        return self._todo('PICK', 'M1')

    def place(self, goal, gh, feedback):
        # 슬롯 위 -> 직교 하강 -> 열기 -> detach -> 직교 상승
        return self._todo('PLACE', 'M1')

    def pour(self, goal, gh, feedback):
        # 깔때기 위 준비 자세 -> pour_table.lookup(source_ml, amount_ml) (208)
        # -> 입구 점 P 중심으로 0..θ 2°씩 회전한 직교 경로 -> hold_s -> 1s 멈춤 -> 세우기
        return self._todo('POUR', 'M1')

    def funnel_insert(self, goal, gh, feedback):
        return self._todo('FUNNEL_INSERT', 'M1')

    def funnel_remove(self, goal, gh, feedback):
        return self._todo('FUNNEL_REMOVE', 'M1')

    def stir(self, goal, gh, feedback):
        return self._todo('STIR', 'M3')

    def present(self, goal, gh, feedback):
        # 든 튜브를 검사 위치로 (수직 제약) -> view 180이면 wrist3만 180° 회전
        return self._todo('PRESENT', 'M2')
