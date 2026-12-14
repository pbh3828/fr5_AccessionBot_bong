"""U-07."""
import pytest

from color_motion.pour_table import PourTable

ROWS = [
    (30, 60, 0.5, 1.0), (30, 60, 1.0, 2.0), (30, 60, 2.0, 4.0),
    (20, 75, 0.5, 0.8), (20, 75, 1.0, 1.6), (20, 75, 2.0, 3.2),
]


def test_lookup_on_level():
    t = PourTable(ROWS)
    angle, hold, est, code = t.lookup(30, 2.0)
    assert code == 0 and angle == 60 and hold == pytest.approx(1.0) and est == 2.0


def test_lookup_between_levels():
    t = PourTable(ROWS)
    angle, hold, _, code = t.lookup(25, 1.6)
    # 30mL: 1.6 -> 0.8s, 20mL: 1.6 -> 1.0s -> 가운데 0.9s
    assert code == 0 and hold == pytest.approx(0.9)
    assert angle in (60, 75)


@pytest.mark.parametrize('src,want', [(10, 2.0), (35, 2.0), (30, 5.0)])
def test_lookup_out_of_range(src, want):
    assert PourTable(ROWS).lookup(src, want)[3] == 208
