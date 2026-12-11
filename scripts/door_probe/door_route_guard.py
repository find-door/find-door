"""현재 Nav2 경로가 확인된 통과 불가 문을 가로지르는지 확인한다."""

import math


def blocked_door_ahead(robot, path, doors, *, lookahead=1.6):
    if not path:
        return None
    nearest = min(range(len(path)), key=lambda index: math.dist(robot, path[index]))
    if math.dist(robot, path[nearest]) > .45:
        return None
    start = robot
    remaining = lookahead
    for end in path[nearest:]:
        length = math.dist(start, end)
        if length == 0:
            continue
        if length > remaining:
            end = tuple(a + (b - a) * remaining / length for a, b in zip(start, end))
        for door in doors:
            geometry = door.get('passage_geometry')
            if door.get('passage') != 'blocked' or not geometry:
                continue
            x, y = door['position'][:2]
            nx, ny = geometry['normal_xy']
            a = (start[0]-x)*nx + (start[1]-y)*ny
            b = (end[0]-x)*nx + (end[1]-y)*ny
            if a*b > 0 or a == b:
                continue
            fraction = a / (a-b)
            cx = start[0] + (end[0]-start[0])*fraction - x
            cy = start[1] + (end[1]-start[1])*fraction - y
            if abs(-ny*cx + nx*cy) <= geometry['aperture_width_m']/2:
                return door['id']
        remaining -= length
        if remaining <= 0:
            break
        start = end
    return None
