"""미탐색 경계의 연결성, 목표 제외와 좌표 변환을 검증한다."""

import math

import numpy as np
import pytest

from frontier_explorer import Grid, select_frontier


def test_rotated_occupancy_origin_round_trips_cell_center():
    grid = Grid(np.zeros((30, 40), dtype=np.int8), .05, (-3., 2.), math.pi/3)
    assert grid.cell(grid.world(14, 25)) == (14, 25)


def test_frontier_goal_uses_free_cell_and_faces_unknown():
    data = np.full((20, 40), -1, dtype=np.int8)
    data[:, :25] = 0
    grid = Grid(data, .1, (0., 0.))
    goal = select_frontier(grid, (.5, .5))
    assert goal is not None and data[grid.cell((goal['x'], goal['y']))] == 0
    assert data[grid.cell(goal['frontier'])] == -1
    assert goal['yaw'] == pytest.approx(0.)
    assert goal['group_cells'] == 20


def test_occupied_wall_does_not_connect_disjoint_free_areas():
    data = np.zeros((25, 40), dtype=np.int8)
    data[:, 18] = 100
    data[:, 36:] = -1
    assert select_frontier(Grid(data, .1, (0., 0.)), (.6, 1.2)) is None


def test_blacklisted_boundary_goal_is_skipped_without_reusing_nearby_cell():
    data = np.full((20, 40), -1, dtype=np.int8)
    data[:, :25] = 0
    grid = Grid(data, .1, (0., 0.))
    first = select_frontier(grid, (.5, .5))
    excluded = [(first['x'], first['y'])]
    second = select_frontier(grid, (.5, .5), excluded)
    assert second is not None
    assert math.dist(excluded[0], (second['x'], second['y'])) >= .7


def test_occupied_corner_or_unknown_robot_cell_yields_no_goal():
    data = np.zeros((20, 20), dtype=np.int8)
    data[0, 0] = 100
    data[:, 15:] = -1
    grid = Grid(data, .1, (0., 0.))
    for point in ((.05, .05), (1.8, 1.8), (-1., 0.)):
        assert select_frontier(grid, point) is None
