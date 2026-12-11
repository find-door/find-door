"""개구 폭은 분리된 틈의 합이나 깊이 누락을 통과 가능 폭으로 세지 않는다."""

import numpy as np
import pytest

from mapping_semantic.door_passage import estimate_clear_width, passage_status


def measure(open_columns, *, missing=()):
    depth = np.full((100, 160), 2., dtype=float)
    for start, end in open_columns:
        depth[:, start:end] = 3.
    for start, end in missing:
        depth[:, start:end] = np.nan
    k = np.array([[100., 0., 80.], [0., 100., 50.], [0., 0., 1.]])
    return estimate_clear_width(depth, k, (40, 15, 120, 85), (0., 0., 1.), -2.)


def test_clear_width_uses_wall_distance_not_back_wall():
    result = measure([(65, 100)])
    assert result['clear_width_m'] == pytest.approx(.70)
    assert passage_status('open', result, .60) == 'passable'
    assert passage_status('closed', result, .60) == 'blocked'


def test_separate_narrow_gaps_cannot_be_added():
    result = measure([(40, 60), (90, 115)])
    assert result['clear_width_m'] == pytest.approx(.50)
    assert passage_status('open', result, .60) == 'blocked'


def test_missing_depth_is_not_a_wall_or_clear_gap():
    result = measure([(55, 79)], missing=[(79, 111)])
    assert result['clear_width_m'] == pytest.approx(.48)
    assert not result['fully_observed']
    assert passage_status('open', result, .60) == 'unknown'
    assert passage_status('unknown', result, .60) == 'unknown'
