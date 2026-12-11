"""깊이 관측으로 확인한 문 개구부의 연속 유효 폭을 계산한다."""

import math

import numpy as np


def estimate_clear_width(depth, k, bbox, normal, offset):
    """벽 뒤가 관측된 연속 열의 폭과 미관측 열 존재 여부를 반환한다."""
    x0, y0, x1, y1 = bbox
    x_start, x_stop = math.ceil(x0), math.floor(x1)
    height = y1 - y0
    y_start = math.ceil(y0 + .32 * height)
    y_stop = math.floor(y0 + .70 * height)
    if x_stop - x_start < 6 or y_stop - y_start < 5:
        return None
    pixels_x = np.arange(x_start, x_stop)
    pixels_y = np.arange(y_start, y_stop)
    measured = depth[y_start:y_stop, x_start:x_stop]
    valid = np.isfinite(measured) & (measured >= .2) & (measured <= 10.)
    nx, ny, nz = normal
    x_rays = (pixels_x - k[0, 2]) / k[0, 0]
    y_rays = (pixels_y - k[1, 2]) / k[1, 1]
    directions = nx*x_rays[None, :] + ny*y_rays[:, None] + nz
    residual = np.where(valid, measured, 0.) * directions + offset
    # 약간의 벽면 잡음과 가림을 통과 여유로 계산하지 않는다.
    supported = valid.mean(axis=0) >= .8
    recessed = (valid & (residual >= .35)).mean(axis=0) >= .8
    edges = np.flatnonzero(np.diff(np.r_[False, supported & recessed, False]))
    scan_y = (float(pixels_y.mean()) - k[1, 2]) / k[1, 1]

    def on_plane(pixel_x):
        ray = np.array([(pixel_x-k[0, 2])/k[0, 0], scan_y, 1.])
        denominator = float(ray @ normal)
        distance = -offset / denominator if abs(denominator) > 1e-6 else -1.
        return distance * ray if .2 <= distance <= 10. else None

    width = 0.
    for left, right in zip(edges[::2], edges[1::2]):
        endpoints = [on_plane(x_start + index - .5) for index in (left, right)]
        if any(point is None for point in endpoints):
            return None
        width = max(width, math.dist(*endpoints))
    return dict(clear_width_m=width, fully_observed=bool(supported.all()))


def passage_status(state, measurement, required_width):
    """닫힘과 좁은 개구부를 구분하고 미관측 깊이는 불명으로 남긴다."""
    if state == 'closed':
        return 'blocked'
    if state != 'open' or measurement is None:
        return 'unknown'
    if measurement['clear_width_m'] >= required_width:
        return 'passable'
    if measurement['fully_observed']:
        return 'blocked'
    return 'unknown'
