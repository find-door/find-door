"""중앙 설비실을 돌아갈 수 있는 두 복도와 네 출입문이 있는 순찰 월드."""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from generate_worlds import box, make_world, model
from patrol_world import DOOR_HEIGHT, DOOR_WIDTH, WALL_COLOR, WALL_HEIGHT, add_doors, door_specs

ROOT = Path(__file__).resolve().parents[2]
WORLD_NAME = 'door_patrol_loop_v1'
WORLD_PATH = ROOT / 'src/mapping_gazebo/worlds' / f'{WORLD_NAME}.sdf'
MANIFEST_PATH = ROOT / 'src/mapping_gazebo/config' / f'{WORLD_NAME}.json'

OUTER_X = 7.35
OUTER_Y = 6.35
FACADE_X = 4.5
HALL_X = 2.5
CONNECTOR_Y = 4.2
STATION_Y = 1.9
CORE_HALF_X = .9
CORE_HALF_Y = 2.65
ALCOVE_HALF_Y = .8
DOORS = (
    ('west_office', -FACADE_X, -STATION_Y, math.pi, 45),
    ('west_store', -FACADE_X, STATION_Y, math.pi, 0),
    ('east_workshop', FACADE_X, STATION_Y, 0., 90),
    ('east_lab', FACADE_X, -STATION_Y, 0., 0),
)


def manifest():
    return dict(
        schema_version=1, world_name=WORLD_NAME, room_count=4, roof=False,
        independent_test=False,
        spawn=dict(x=-HALL_X, y=-5.2, yaw=math.pi / 2),
        bounds=dict(building=dict(x=[-OUTER_X, OUTER_X], y=[-OUTER_Y, OUTER_Y]),
                    central_block=dict(x=[-CORE_HALF_X, CORE_HALF_X],
                                       y=[-CORE_HALF_Y, CORE_HALF_Y])),
        doors=door_specs(DOORS),
        ground_truth_policy='문 위치·상태는 시험 제어와 사후 평가 전용이며 인식 입력으로 사용하지 않음',
    )


def _walls(world):
    walls = model(world, 'building_walls')
    for sign, side in ((-1, 'west'), (1, 'east')):
        box(walls, f'outer_{side}', (sign * OUTER_X, 0., WALL_HEIGHT / 2),
            (.12, 2 * OUTER_Y, WALL_HEIGHT), WALL_COLOR)
        box(walls, f'{side}_recess_back', (sign * 6.65, 0., WALL_HEIGHT / 2),
            (.12, 2 * ALCOVE_HALF_Y, WALL_HEIGHT), WALL_COLOR)
        for y, end in ((-ALCOVE_HALF_Y, 'south'), (ALCOVE_HALF_Y, 'north')):
            box(walls, f'{side}_recess_{end}', (sign * (FACADE_X + OUTER_X) / 2, y, WALL_HEIGHT / 2),
                (OUTER_X - FACADE_X, .12, WALL_HEIGHT), WALL_COLOR)
        for y, end in ((-STATION_Y, 'south'), (STATION_Y, 'north')):
            low = -OUTER_Y if y < 0 else ALCOVE_HALF_Y
            high = -ALCOVE_HALF_Y if y < 0 else OUTER_Y
            for index, (start, stop) in enumerate(((low, y - DOOR_WIDTH / 2),
                                                   (y + DOOR_WIDTH / 2, high))):
                box(walls, f'{side}_{end}_{index}',
                    (sign * FACADE_X, (start + stop) / 2, WALL_HEIGHT / 2),
                    (.1, stop - start, WALL_HEIGHT), WALL_COLOR)
            box(walls, f'{side}_{end}_over_door',
                (sign * FACADE_X, y, (DOOR_HEIGHT + WALL_HEIGHT) / 2),
                (.1, DOOR_WIDTH, WALL_HEIGHT - DOOR_HEIGHT), WALL_COLOR)
    for sign, end in ((-1, 'south'), (1, 'north')):
        box(walls, f'outer_{end}', (0., sign * OUTER_Y, WALL_HEIGHT / 2),
            (2 * OUTER_X + .12, .12, WALL_HEIGHT), WALL_COLOR)
    box(walls, 'central_block', (0., 0., WALL_HEIGHT / 2),
        (2 * CORE_HALF_X, 2 * CORE_HALF_Y, WALL_HEIGHT), (.74, .76, .78, 1.))


def make_loop_world():
    root = ET.fromstring(make_world('negative'))
    root.insert(0, ET.Comment(' loop_patrol_world.py 생성: 폐루프 복도·막다른 분기·중앙 설비실. '))
    world = root.find('world')
    world.set('name', WORLD_NAME)
    for item in world.findall('model'):
        world.remove(item)
    floor = model(world, 'floor')
    box(floor, 'foundation', (0., 0., -.05),
        (2 * OUTER_X + 2., 2 * OUTER_Y + 2., .1), (.63, .65, .67, 1.))
    _walls(world)
    add_doors(world, door_specs(DOORS))

    furnishings = model(world, 'furnishings')
    box(furnishings, 'south_guard_post', (0.65, -5.68, .66),
        (.75, .65, 1.32), (.84, .59, .27, 1.))
    box(furnishings, 'north_service_cabinet', (-.7, 5.75, .7),
        (1.25, .48, 1.4), (.38, .48, .53, 1.))
    box(furnishings, 'recess_cart', (5.93, .28, .36),
        (.72, .48, .72), (.35, .43, .47, 1.))
    for identifier, x, y, _, _ in DOORS:
        sign = 1 if x > 0 else -1
        box(furnishings, f'{identifier}_shelf', (sign * 6.75, y + math.copysign(2., y), .52),
            (.6, 1.25, 1.04), (.52, .46, .37, 1.))
    ET.indent(root, space='  ')
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='저장된 SDF와 정답 JSON의 재생성 일치 확인')
    args = parser.parse_args(argv)
    outputs = {
        WORLD_PATH: make_loop_world(),
        MANIFEST_PATH: json.dumps(manifest(), ensure_ascii=False, indent=2, allow_nan=False) + '\n',
    }
    if args.check:
        for path, content in outputs.items():
            if not path.is_file() or path.read_text() != content:
                parser.error(f'재생성 내용과 다릅니다: {path}')
        print('순환 월드·정답 JSON 재생성 일치')
        return
    if any(path.exists() for path in outputs):
        parser.error('기존 파일을 덮어쓰지 않습니다. 비교에는 --check를 사용하세요')
    for path, content in outputs.items():
        path.write_text(content)
        print(path)


if __name__ == '__main__':
    main()
