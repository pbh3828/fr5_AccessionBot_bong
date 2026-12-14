"""color_model_node: ~/plan, ~/fit (P04 3.4). 계산은 core.py가 한다."""
import os

import numpy as np
import rclpy
from color_interfaces.msg import Recipe as RecipeMsg
from color_interfaces.srv import FitModel, PlanRecipe
from rclpy.node import Node

from color_bringup import config
from color_model import core

CODE_OK, CODE_CONFIG_MISSING, CODE_INFEASIBLE = 0, 208, 402
COLOR_KEYS = ['total_ml', 'min_ml', 'mix_max_ml', 'infeasible_delta_e', 'eps_file']


class ColorModelNode(Node):
    def __init__(self):
        super().__init__('color_model')
        self.declare_parameter('config_dir', config.default_config_dir())
        self.declare_parameter('data_dir', config.default_data_dir())
        self.cfg_dir = self.get_parameter('config_dir').value
        self.p = config.load('color.yaml', self.cfg_dir)

        miss = config.missing(self.p, COLOR_KEYS)
        self.E, self.a0 = self._load_eps()
        if self.E is None:
            miss.append('eps.yaml: E, a0')
        if miss:
            self.get_logger().error(f'설정값이 비어 있어요(208): {miss}. 서비스를 열지 않습니다')
            return
        self.create_service(PlanRecipe, '~/plan', self.on_plan)
        self.create_service(FitModel, '~/fit', self.on_fit)
        self.get_logger().info('color_model 준비 완료')

    def _load_eps(self):
        eps = config.load(self.p.get('eps_file') or 'eps.yaml', self.cfg_dir)
        if eps.get('E') is None or eps.get('a0') is None:
            return None, None
        return np.array(eps['E'], float), np.array(eps['a0'], float)

    def on_plan(self, req, res):
        target = np.array(req.target.absorbance, float)
        if req.mode == PlanRecipe.Request.INITIAL:
            r = core.initial_recipe(target, self.a0, self.E, self.p)
        else:
            current = np.array(req.current.absorbance, float)
            r = core.correction_recipe(target, current, req.cell.mix_total_ml,
                                       self.a0, self.E, self.p)
        res.recipe = RecipeMsg(add_ml=[float(v) for v in r.add_ml],
                               composition=[float(v) for v in r.composition],
                               total_ml=float(r.total_ml),
                               predicted_delta_e=float(r.predicted_delta_e),
                               feasible=r.feasible, reason=r.reason)
        res.code = CODE_OK if r.feasible else CODE_INFEASIBLE
        self.get_logger().info(f'plan mode={req.mode} add={r.add_ml} code={res.code} {r.reason}')
        return res

    def on_fit(self, req, res):
        # 선택 기능 G10. 지금은 samples.csv만 쓴다 (include_runs 미구현)
        from color_model.fit_eps import read_samples
        try:
            samples = read_samples(req.samples_path)
            a0 = core.fit_a0(samples)
            E, _ = core.fit_eps(samples, a0)
        except (OSError, ValueError) as e:
            self.get_logger().error(f'fit 실패: {e}')
            res.code = CODE_CONFIG_MISSING
            return res
        res.eps = [float(v) for v in E.reshape(-1)]
        res.a0 = [float(v) for v in a0]
        res.mix_mean_de = -1.0
        res.code = CODE_OK
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ColorModelNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
