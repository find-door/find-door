"""정답 기하는 사후 탐색률과 문 검출 오차 계산에만 사용한다."""

import numpy as np
import pytest

from exploration_metrics import door_metrics, surveyed_area
from frontier_explorer import Grid


def test_coverage_ignores_solid_model_footprint(tmp_path):
    path = tmp_path / 'world.sdf'
    path.write_text('''<sdf><world><model><pose>1 0.5 0 0 0 0</pose><link><collision>
      <geometry><box><size>0.4 1 1</size></box></geometry>
      </collision></link></model></world></sdf>''')
    cells = np.zeros((10, 20), dtype=np.int8)
    cells[:, 10:] = -1
    result = surveyed_area(Grid(cells, .1, (0., 0.)), (0., 0., 0.), path,
                           dict(x=[0., 2.], y=[0., 1.]))
    assert result['reference_free_area_m2'] == pytest.approx(1.6)
    assert result['coverage_fraction'] == pytest.approx(.5)


def test_precision_counts_duplicate_ids_as_false_positives():
    scores = door_metrics(dict(doors=[
        dict(observed_ids=['door_1', 'door_2'], expected_state='closed',
             fresh_state_observations=dict(closed=4, open=1, unknown=2)),
        dict(observed_ids=[], expected_state='open', fresh_state_observations={}),
    ], unmatched_ids=['door_3']))
    assert scores['false_positives'] == 2
    assert scores['detection_precision'] == pytest.approx(1/3)
    assert scores['detection_recall'] == .5
    assert scores['state_accuracy'] == .8
