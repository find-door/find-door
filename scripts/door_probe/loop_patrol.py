"""복도 정찰, 중앙 장애물 우회와 같은 문 재방문의 검증 경로."""

import math

from loop_patrol_world import CONNECTOR_Y, CORE_HALF_X, CORE_HALF_Y, HALL_X, STATION_Y

DETOUR_STAGE = 'cross_central_block'
REVISIT_TARGET = 'east_lab'


def move(name, x, y, yaw):
    return dict(name=name, label=name, kind='move', x=x, y=y, yaw=yaw)


def scan(name, seconds=7.):
    return dict(name=name, label=name, kind='scan', duration_sim_sec=seconds)


def turn(name, yaw):
    return dict(name=name, label=name, kind='turn', yaw=yaw)


def stages():
    north = math.pi / 2
    return [
        move('west_office_pose', -HALL_X, -STATION_Y, math.pi),
        scan('west_office_scan'),
        move('west_store_pose', -HALL_X, STATION_Y, math.pi),
        scan('west_store_scan'),
        move('north_west_junction', -HALL_X, CONNECTOR_Y, 0.),
        move('north_east_junction', HALL_X, CONNECTOR_Y, -north),
        move('east_workshop_pose', HALL_X, STATION_Y, 0.),
        scan('east_workshop_scan'),
        move('east_lab_pose', HALL_X, -STATION_Y, 0.),
        scan('east_lab_scan'),
        move('south_east_junction', HALL_X, -CONNECTOR_Y, math.pi),
        move('south_west_junction', -HALL_X, -CONNECTOR_Y, north),
        move('detour_start', -HALL_X, -STATION_Y, 0.),
        move(DETOUR_STAGE, HALL_X, -STATION_Y, north),
        move('loop_park', HALL_X, CONNECTOR_Y, north),
        scan('loop_park_wait', 3.),
    ]


def revisit_stages():
    north = math.pi / 2
    return [
        dict(name='revisit_open_change', label='시야 밖 동쪽 문 열기', kind='change', angle_deg=90, state='open'),
        scan('revisit_open_away', 3.),
        move('revisit_open_return', HALL_X, -STATION_Y, 0.),
        scan('revisit_open_scan'),
        move('revisit_open_leave', HALL_X, CONNECTOR_Y, north),
        dict(name='revisit_closed_change', label='시야 밖 동쪽 문 닫기', kind='change', angle_deg=0, state='closed'),
        scan('revisit_closed_away', 3.),
        move('revisit_closed_return', HALL_X, -STATION_Y, 0.),
        scan('revisit_closed_scan'),
        turn('revisit_finish_turn', north),
        scan('revisit_finish_wait', 3.),
    ]


def evaluate_detour(history, stage):
    """실제 odom에서 장애물 양옆을 잇는 우회가 있었는지 검사한다."""
    positions = [stage['begin_odom'][:2]]
    positions.extend(row['odom'][:2] for row in history if row['stage'] == DETOUR_STAGE)
    positions.append(stage['end_odom'][:2])
    direct = math.dist(positions[0], positions[-1])
    traveled = sum(math.dist(start, end) for start, end in zip(positions, positions[1:]))
    crosses_core_x = [y for x, y in positions if abs(x) <= CORE_HALF_X]
    clearance = min(
        math.hypot(max(abs(x) - CORE_HALF_X, 0.), max(abs(y) - CORE_HALF_Y, 0.))
        for x, y in positions
    )
    # 양 끝의 직선은 설비실과 겹친다. 실제 로봇 중심은 설비실을 0.22m 이상 피해야 한다.
    passed = (positions[0][0] < -CORE_HALF_X < CORE_HALF_X < positions[-1][0]
              and all(abs(y) < CORE_HALF_Y for _, y in (positions[0], positions[-1]))
              and bool(crosses_core_x) and clearance >= .22 and traveled > direct + 1.)
    return dict(passed=passed, direct_distance_m=direct, traveled_distance_m=traveled,
                minimum_core_clearance_m=clearance, samples=len(positions))
