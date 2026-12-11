"""순환 월드 구조, 기존 월드 호환, 우회 판정을 검증한다."""

import json
import math
import xml.etree.ElementTree as ET

import pytest

import loop_patrol
import loop_patrol_world as layout
from test_patrol_world import collisions, inside


def test_generated_world_and_manifest_match_layout():
    world = ET.fromstring(layout.make_loop_world()).find('world')
    truth = layout.manifest()
    assert world.get('name') == truth['world_name']
    assert len(truth['doors']) == truth['room_count'] == 4
    assert layout.WORLD_PATH.read_text() == layout.make_loop_world()
    assert json.loads(layout.MANIFEST_PATH.read_text()) == truth
    for door in truth['doors']:
        x, y, _ = door['center_world_xyz']
        walls = collisions(world, {'building_walls'})
        assert not any(inside(model, box, (x, y, 1.)) for model, box in walls)
        assert any(inside(model, box, (x, y, 2.7)) for model, box in walls)
        assert world.find(f"model[@name='{door['leaf_model']}']") is not None


def test_both_loop_connectors_clear_the_robot_and_side_recesses_end():
    world = ET.fromstring(layout.make_loop_world()).find('world')
    geometry = collisions(world)

    def free(x, y):
        return not any(inside(model, box, (x, y, .35)) for model, box in geometry)

    for y in (-layout.CONNECTOR_Y, layout.CONNECTOR_Y):
        assert all(free(x / 10, y + offset) for x in range(-25, 26) for offset in (-.25, .25))
    for x in (-layout.HALL_X, layout.HALL_X):
        assert all(free(x + offset, y / 10) for y in range(-42, 43) for offset in (-.25, .25))
    assert not free(0., -layout.STATION_Y)
    for sign in (-1, 1):
        assert free(sign * 5.1, 0.)
        assert not free(sign * 6.65, 0.)


def test_detour_goal_is_across_the_obstructed_line():
    plan = loop_patrol.stages()
    index = next(i for i, entry in enumerate(plan) if entry['name'] == loop_patrol.DETOUR_STAGE)
    begin, end = plan[index - 1:index + 1]
    assert begin['x'] < -layout.CORE_HALF_X < layout.CORE_HALF_X < end['x']
    assert begin['y'] == end['y'] and abs(begin['y']) < layout.CORE_HALF_Y
    assert {door['id'] for door in layout.manifest()['doors']}.issubset(
        {step['name'].removesuffix('_scan') for step in plan})
    replay = loop_patrol.revisit_stages()
    assert layout.manifest()['doors'][-1]['id'] == loop_patrol.REVISIT_TARGET
    assert [step['state'] for step in replay if step['kind'] == 'change'] == ['open', 'closed']


@pytest.mark.parametrize('route_y,passed', [(4.2, True), (-4.2, True), (-1.9, False)])
def test_detour_assessment_rejects_direct_block_crossing(route_y, passed):
    begin, end = (-2.5, -1.9), (2.5, -1.9)
    stage = dict(begin_odom=[*begin, 0.], end_odom=[*end, 0.])
    points = [begin, (-2.5, route_y), (0., route_y), (2.5, route_y), end]
    history = [dict(stage=loop_patrol.DETOUR_STAGE, odom=[*point, 0.]) for point in points]
    result = loop_patrol.evaluate_detour(history, stage)
    assert result['passed'] == passed
    assert result['direct_distance_m'] == math.dist(begin, end)
