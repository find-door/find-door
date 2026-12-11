"""평가 전용 월드 기하와 관측 지도를 비교한다."""

import math
import xml.etree.ElementTree as ET

import numpy as np


def surveyed_area(grid, map_from_world, world_file, bounds, *, sample_step=.10):
    """배치의 바닥 영역 중 SLAM이 관측한 비율을 계산한다."""
    xmin, xmax = bounds['x']
    ymin, ymax = bounds['y']
    x, y = np.meshgrid(np.arange(xmin+sample_step/2, xmax, sample_step),
                       np.arange(ymin+sample_step/2, ymax, sample_step))
    free = np.ones_like(x, dtype=bool)
    for model in ET.parse(world_file).findall('world/model'):
        tx, ty, tz, _, _, yaw = map(float, model.findtext('pose', default='0 0 0 0 0 0').split())
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c*(x-tx) + s*(y-ty), -s*(x-tx) + c*(y-ty)
        for collider in model.findall('link/collision'):
            size = collider.findtext('geometry/box/size')
            if not size:
                raise ValueError('자유 바닥 평가는 box 충돌체 시험 월드에만 적용됩니다')
            sx, sy, sz = map(float, size.split())
            cx, cy, cz, roll, pitch, rotated = map(
                float, collider.findtext('pose', default='0 0 0 0 0 0').split())
            if any((roll, pitch, rotated)):
                raise ValueError('회전된 collision pose는 바닥 래스터 평가에 지원되지 않습니다')
            if abs(.25-tz-cz) <= sz/2:
                free &= (abs(lx-cx) > sx/2) | (abs(ly-cy) > sy/2)
    ox, oy, theta = map_from_world
    c, s = math.cos(theta), math.sin(theta)
    mx, my = ox+c*x-s*y-grid.origin[0], oy+s*x+c*y-grid.origin[1]
    c, s = math.cos(grid.yaw), math.sin(grid.yaw)
    rows = np.floor((-s*mx+c*my)/grid.resolution).astype(int)
    cols = np.floor((c*mx+s*my)/grid.resolution).astype(int)
    valid = free & (rows >= 0) & (cols >= 0) & (rows < grid.cells.shape[0]) & (cols < grid.cells.shape[1])
    observed = np.count_nonzero(grid.cells[rows[valid], cols[valid]] >= 0)
    total = np.count_nonzero(free)
    if not total:
        raise ValueError('평가할 자유 바닥이 없습니다')
    return dict(coverage_fraction=observed/total, surveyed_free_area_m2=observed*sample_step**2,
                reference_free_area_m2=total*sample_step**2, sample_step_m=sample_step)


def door_metrics(evaluation):
    doors = evaluation['doors']
    matched = sum(bool(row['observed_ids']) for row in doors)
    duplicates = sum(max(0, len(row['observed_ids'])-1) for row in doors)
    false_positives = len(evaluation['unmatched_ids']) + duplicates
    states = sum(sum(row['fresh_state_observations'].get(state, 0) for state in ('open', 'closed'))
                 for row in doors)
    correct = sum(row['fresh_state_observations'].get(row['expected_state'], 0) for row in doors)
    return dict(matched_doors=matched, reference_doors=len(doors), false_positives=false_positives,
                detection_precision=matched/(matched+false_positives) if matched+false_positives else None,
                detection_recall=matched/len(doors) if doors else None,
                correct_state_observations=correct, known_state_observations=states,
                state_accuracy=correct/states if states else None)
