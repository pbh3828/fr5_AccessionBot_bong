"""U-01 ~ U-06 (P05 10절). colcon test 또는 python3 -m pytest 로 실행."""
import numpy as np
import pytest

from color_model import core

# 가상 ε: 행 = 채널(R,G,B), 열 = 염료(R,B,Y)
E = np.array([[0.05, 1.20, 0.02],
              [1.00, 0.40, 0.15],
              [0.30, 0.10, 1.10]])
A0 = np.array([0.02, 0.03, 0.04])
P = dict(total_ml=20.0, min_ml=1.0, mix_max_ml=40.0, infeasible_delta_e=10.0)


def a_of(c):
    return A0 + E @ np.asarray(c, float)


# U-01
def test_absorbance():
    w = [200.0, 210.0, 220.0]
    assert np.allclose(core.absorbance(w, w), 0.0)
    lin_w = core.srgb_to_linear(w)
    tube = core.linear_to_srgb(lin_w / 10.0) * 255.0
    assert np.allclose(core.absorbance(tube, w), 1.0, atol=1e-6)


# U-02
def test_fit_eps():
    samples = [dict(R_ml=0, B_ml=0, Y_ml=0, W_ml=20, A_r=A0[0], A_g=A0[1], A_b=A0[2])]
    for i, key in enumerate(['R_ml', 'B_ml', 'Y_ml']):
        for dye_ml in (1, 2, 4, 6, 8):          # 염료마다 5개, 15개
            c = np.zeros(3)
            c[i] = dye_ml / 20.0
            a = a_of(c)
            s = dict(R_ml=0, B_ml=0, Y_ml=0, W_ml=20 - dye_ml, A_r=a[0], A_g=a[1], A_b=a[2])
            s[key] = dye_ml
            samples.append(s)
    a0 = core.fit_a0(samples)
    E_fit, r2 = core.fit_eps(samples, a0)
    assert np.allclose(a0, A0)
    assert np.all(np.abs(E_fit - E) <= 0.01 * np.abs(E) + 1e-12)
    assert np.all(r2 > 0.999)


# U-03
@pytest.mark.parametrize('c', [(0.25, 0.25, 0.0), (0.0, 0.15, 0.35), (0.2, 0.0, 0.4)])
def test_composition(c):
    got, _ = core.composition(a_of(c), A0, E)
    assert np.allclose(got, c, atol=1e-6)


def test_composition_over_one():
    got, _ = core.composition(a_of((0.8, 0.6, 0.0)), A0, E)
    assert got.sum() == pytest.approx(1.0)


# U-04
def test_initial_recipe_t1():
    r = core.initial_recipe(a_of((0.25, 0.25, 0.0)), A0, E, P)
    assert r.add_ml == pytest.approx([5.0, 5.0, 0.0, 10.0])
    assert r.feasible
    assert r.predicted_delta_e < 0.5


def test_initial_recipe_small_dropped():
    r = core.initial_recipe(a_of((0.25, 0.25, 0.04)), A0, E, P)   # Y 0.8mL
    assert r.add_ml[2] == 0.0


def test_initial_recipe_infeasible():
    # 초록 채널만 아주 짙고 나머지는 물보다 밝은, 염료로 만들 수 없는 색
    target = np.array([0.0, A0[1] + 2.5, 0.0])
    r = core.initial_recipe(target, A0, E, P)
    assert not r.feasible


# U-05
def test_correction_p02_example():
    target = a_of((0.25, 0.25, 0.0))
    result = a_of((6 / 20, 4 / 20, 0.0))          # R 6, B 4, W 10mL
    r = core.correction_recipe(target, result, 20.0, A0, E, P)
    assert r.total_ml == pytest.approx(24.0, abs=1e-6)
    assert r.add_ml == pytest.approx([0.0, 2.0, 0.0, 2.0])
    assert r.feasible


def test_correction_overflow():
    target = a_of((0.25, 0.25, 0.0))
    result = a_of((0.6, 0.1, 0.0))                 # R 12, B 2, W 6 -> V' = 48 > 40
    r = core.correction_recipe(target, result, 20.0, A0, E, P)
    assert not r.feasible and '넘침' in r.reason


def test_correction_too_small():
    target = a_of((0.25, 0.25, 0.0))
    result = a_of((0.25, 0.24, 0.0))
    r = core.correction_recipe(target, result, 20.0, A0, E, P)
    assert not r.feasible and '적음' in r.reason


# U-06
def test_delta_e():
    assert core.delta_e((50, 0, 0), (50, 3, 4)) == pytest.approx(5.0)
