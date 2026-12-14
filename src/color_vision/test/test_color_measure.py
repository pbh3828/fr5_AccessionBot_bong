"""U-12의 가상 영상 버전 (실물 사진이 생기면 저장 사진으로 바꾼다)."""
import numpy as np

from color_vision import color_measure as cm


def synthetic(level_row=300):
    img = np.full((600, 400, 3), 240, np.uint8)          # 백라이트
    img[level_row:550, 150:250] = (180, 90, 150)          # 액체
    img[level_row - 2:level_row + 2, 150:250] = 60        # 메니스커스 (어두운 띠)
    return img


def test_measure_and_level():
    img = synthetic(300)
    m = cm.measure(img, [170, 400, 60, 100], [20, 20, 60, 60])
    assert m is not None and np.all(m['absorbance'] > 0)
    row = cm.find_meniscus_row(img, [195, 100, 10, 450])
    assert abs(row - 300) <= 2
    assert cm.row_to_ml(400, [[500, 10], [300, 30]]) == 20.0


def test_saturated_white():
    img = np.full((100, 100, 3), 255, np.uint8)
    assert cm.measure(img, [0, 0, 10, 10], [50, 50, 10, 10]) is None
