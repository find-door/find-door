"""SLAM 점유지도에서 도달 가능한 미탐색 경계를 찾는다."""

from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple[float, float]
    yaw: float = 0.

    @classmethod
    def from_message(cls, message):
        info = message.info
        pose = info.origin
        yaw = math.atan2(2 * (pose.orientation.w * pose.orientation.z
                              + pose.orientation.x * pose.orientation.y),
                         1 - 2 * (pose.orientation.y**2 + pose.orientation.z**2))
        if message.header.frame_id != 'map' or info.resolution <= 0:
            raise ValueError('map 프레임의 양수 해상도 점유지도가 필요합니다')
        return cls(np.asarray(message.data, dtype=np.int8).reshape(info.height, info.width),
                   info.resolution, (pose.position.x, pose.position.y), yaw)

    def world(self, row, column):
        x, y = (column + .5) * self.resolution, (row + .5) * self.resolution
        cos, sin = math.cos(self.yaw), math.sin(self.yaw)
        return self.origin[0] + cos*x - sin*y, self.origin[1] + sin*x + cos*y

    def cell(self, point):
        x, y = point[0] - self.origin[0], point[1] - self.origin[1]
        cos, sin = math.cos(self.yaw), math.sin(self.yaw)
        return math.floor((-sin*x + cos*y) / self.resolution), math.floor((cos*x + sin*y) / self.resolution)


def select_frontier(grid, robot, excluded=(), *, clearance=.45, minimum_travel=.55):
    """장애물을 통과하지 않고 미확인 경계를 관측할 수 있는 목표를 선택한다."""
    if not grid.cells.size:
        return None
    free = grid.cells == 0
    unknown = grid.cells < 0
    cross = ndimage.generate_binary_structure(2, 1)
    obstacles = ~free & ~unknown
    clear = free & (ndimage.distance_transform_edt(~obstacles) * grid.resolution >= clearance
                    if obstacles.any() else True)
    components, _ = ndimage.label(clear, structure=cross)
    if not components.any():
        return None
    row, col = grid.cell(robot)
    if not (0 <= row < free.shape[0] and 0 <= col < free.shape[1] and free[row, col]):
        return None
    if not clear[row, col]:
        # 시작 위치가 장애물 여유 안에 있을 때 짧은 자유 공간 연결만 허용한다.
        escape, _ = ndimage.label(free, structure=cross)
        local, = np.where((clear & (escape == escape[row, col])).ravel())
        if not local.size:
            return None
        rows, cols = np.unravel_index(local, free.shape)
        distance = np.hypot(rows - row, cols - col) * grid.resolution
        nearest = int(np.argmin(distance))
        if distance[nearest] > clearance:
            return None
        row, col = rows[nearest], cols[nearest]
    reachable = components == components[row, col]
    boundary = free & ndimage.binary_dilation(unknown, structure=cross)
    distance, nearest = ndimage.distance_transform_edt(~reachable, return_indices=True)
    boundary &= distance * grid.resolution <= .55
    labels, _ = ndimage.label(boundary, structure=ndimage.generate_binary_structure(2, 2))
    sizes = np.bincount(labels.ravel())
    labels_to_keep = sizes >= max(3, math.ceil(.22 / grid.resolution))
    labels_to_keep[0] = False
    rows, cols = np.where(labels_to_keep[labels])
    if not rows.size:
        return None
    goal_rows, goal_cols = nearest[:, rows, cols]
    best = None
    best_score = -math.inf
    for front_row, front_col, goal_row, goal_col in zip(rows, cols, goal_rows, goal_cols):
        x, y = grid.world(goal_row, goal_col)
        travel = math.hypot(x-robot[0], y-robot[1])
        if travel < minimum_travel or any(math.hypot(x-a, y-b) < .7 for a, b in excluded):
            continue
        group_cells = int(sizes[labels[front_row, front_col]])
        score = min(2., group_cells * grid.resolution) - .5 * travel
        if score <= best_score:
            continue
        if (front_row, front_col) == (goal_row, goal_col):
            adjacent = [(front_row + dr, front_col + dc)
                        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1))
                        if 0 <= front_row + dr < free.shape[0] and 0 <= front_col + dc < free.shape[1]
                        and unknown[front_row + dr, front_col + dc]]
            front_row, front_col = adjacent[0]
        fx, fy = grid.world(front_row, front_col)
        best_score = score
        best = dict(x=x, y=y, yaw=math.atan2(fy-y, fx-x), frontier=[fx, fy],
                    group_cells=group_cells)
    return best
