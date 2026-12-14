"""궤적 다시 나누기 (P05 7.3 2번). ROS를 import하지 않는 순수 함수."""
import numpy as np


def resample(times, positions, velocities, dt):
    """MoveIt 궤적 점을 dt 간격으로 다시 나눈다. 점 사이는 삼차 에르미트 보간.

    times: (n,) s, positions/velocities: (n, 6). velocities가 None이면 유한차분.
    반환: (m, 6) 관절값. 첫 점과 마지막 점을 포함한다.
    """
    t = np.asarray(times, float)
    q = np.asarray(positions, float)
    if velocities is None or len(velocities) != len(q):
        v = np.gradient(q, t, axis=0) if len(q) > 1 else np.zeros_like(q)
    else:
        v = np.asarray(velocities, float)
    if len(t) == 1 or t[-1] <= 0:
        return q[-1:].copy()

    ts = np.arange(0.0, t[-1], dt)
    ts = np.append(ts, t[-1])
    idx = np.clip(np.searchsorted(t, ts, side='right') - 1, 0, len(t) - 2)
    h = t[idx + 1] - t[idx]
    s = np.where(h > 0, (ts - t[idx]) / np.where(h > 0, h, 1), 1.0)[:, None]
    h = h[:, None]
    h00 = 2 * s**3 - 3 * s**2 + 1
    h10 = s**3 - 2 * s**2 + s
    h01 = -2 * s**3 + 3 * s**2
    h11 = s**3 - s**2
    return (h00 * q[idx] + h10 * h * v[idx] + h01 * q[idx + 1] + h11 * h * v[idx + 1])


def max_abs_diff_deg(a_rad, b_rad):
    return float(np.degrees(np.max(np.abs(np.asarray(a_rad) - np.asarray(b_rad)))))
