import numpy as np

from fr5_driver.trajectory import resample


def test_resample_endpoints_and_spacing():
    t = [0.0, 1.0, 2.0]
    q = np.array([[0.0] * 6, [0.5] * 6, [1.0] * 6])
    v = np.array([[0.0] * 6, [0.5] * 6, [0.0] * 6])
    out = resample(t, q, v, 0.008)
    assert np.allclose(out[0], q[0]) and np.allclose(out[-1], q[-1])
    assert len(out) == int(2.0 / 0.008) + 1 or len(out) == int(2.0 / 0.008) + 2
    # 단조 증가 (튀지 않음)
    assert np.all(np.diff(out[:, 0]) >= -1e-9)


def test_resample_passes_waypoints():
    t = [0.0, 0.5, 1.0]
    q = np.array([[0.0] * 6, [0.2] * 6, [0.3] * 6])
    out = resample(t, q, None, 0.01)
    assert np.allclose(out[50], q[1], atol=1e-9)
