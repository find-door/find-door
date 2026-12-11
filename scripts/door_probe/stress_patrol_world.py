"""조명·문 표면·부분 가림이 다른 두 문 동시 관측 시험 월드."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from generate_worlds import box, make_world, model, numbers
from patrol_world import DOOR_HEIGHT, DOOR_WIDTH, WALL_HEIGHT, add_doors, door_specs

ROOT = Path(__file__).resolve().parents[2]
WORLD_NAME = 'door_patrol_stress_v1'
WORLD_PATH = ROOT / 'src/mapping_gazebo/worlds' / f'{WORLD_NAME}.sdf'
MANIFEST_PATH = ROOT / 'src/mapping_gazebo/config' / f'{WORLD_NAME}.json'

TARGET = 'north_passage'
DOORS = (
    ('south_storage', 2.5, -.95, 0., 0),
    (TARGET, 2.5, .95, 0., 90),
)
X_MIN, X_MAX = -4.8, 6.5
Y_MIN, Y_MAX = -4.5, 4.5
AMBIENT = '0.30 0.32 0.36 1'


def manifest():
    return dict(schema_version=1, world_name=WORLD_NAME,
                spawn=dict(x=-.55, y=0., yaw=0.), doors=door_specs(DOORS),
                bounds=dict(building=dict(x=[X_MIN, X_MAX], y=[Y_MIN, Y_MAX])),
                conditions=dict(ambient=AMBIENT, door_finishes=['청회색 강판', '갈색 목재'],
                                partial_occluder='low_crate'),
                ground_truth_policy='문 배치·변경은 Gazebo 시험 제어와 사후 평가에만 사용한다')


def make_stress_world():
    root = ET.fromstring(make_world('negative'))
    root.insert(0, ET.Comment(' stress_patrol_world.py 생성: 비대칭 로비와 나란한 두 출입문. '))
    world = root.find('world')
    world.set('name', WORLD_NAME)
    world.find('scene/ambient').text = AMBIENT
    world.find('light/diffuse').text = '.65 .62 .58 1'
    for item in world.findall('model'):
        world.remove(item)
    floor = model(world, 'floor')
    box(floor, 'slab', ((X_MIN+X_MAX)/2, 0., -.065), (X_MAX-X_MIN+2, 11., .13), (.57, .54, .51, 1.))
    wall = (.77, .74, .68, 1.)
    walls = model(world, 'walls')
    for x, name in ((X_MIN, 'west'), (X_MAX, 'east')):
        box(walls, name, (x, 0., WALL_HEIGHT/2), (.12, Y_MAX-Y_MIN+.12, WALL_HEIGHT), wall)
    for y, name in ((Y_MIN, 'south'), (Y_MAX, 'north')):
        box(walls, name, ((X_MIN+X_MAX)/2, y, WALL_HEIGHT/2), (X_MAX-X_MIN, .12, WALL_HEIGHT), wall)
    width = DOOR_WIDTH / 2
    for index, (start, stop) in enumerate(((Y_MIN, -.95-width), (-.95+width, .95-width),
                                           (.95+width, Y_MAX))):
        box(walls, f'facade_{index}', (2.5, (start+stop)/2, WALL_HEIGHT/2),
            (.1, stop-start, WALL_HEIGHT), wall)
    for _, _, y, _, _ in DOORS:
        box(walls, f'lintel_{y}', (2.5, y, (DOOR_HEIGHT+WALL_HEIGHT)/2),
            (.1, DOOR_WIDTH, WALL_HEIGHT-DOOR_HEIGHT), wall)
    box(walls, 'eastern_partition', (4.5, 0., WALL_HEIGHT/2), (4., .12, WALL_HEIGHT), wall)
    box(walls, 'northwest_corner', (-3.4, 2.6, 1.45), (2.8, .12, 2.9), wall)
    add_doors(world, door_specs(DOORS))
    for door_id, color in (('south_storage', (.24, .37, .46, 1.)),
                           (TARGET, (.48, .31, .19, 1.))):
        leaf = world.find(f"model[@name='door_{door_id}_leaf']")
        for material in leaf.findall('link/visual/material'):
            material.find('ambient').text = numbers(color)
            material.find('diffuse').text = numbers(color)
    furniture = model(world, 'lobby_furniture')
    box(furniture, 'low_crate', (1.25, -1.31, .23), (.4, .44, .46), (.44, .36, .31, 1.))
    box(furniture, 'north_counter', (-2.8, 3.44, .52), (1.1, .55, 1.04), (.29, .32, .33, 1.))
    box(furniture, 'asymmetric_cabinet', (4.85, 3.5, .62), (.77, 1.04, 1.24), (.58, .48, .34, 1.))
    ET.indent(root, space='  ')
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    outputs = {
        WORLD_PATH: make_stress_world(),
        MANIFEST_PATH: json.dumps(manifest(), ensure_ascii=False, indent=2, allow_nan=False) + '\n',
    }
    if args.check:
        for path, content in outputs.items():
            if not path.is_file() or path.read_text() != content:
                parser.error(f'재생성 내용과 다릅니다: {path}')
        print('두 문 시험 월드·정답 JSON 재생성 일치')
        return
    if any(path.exists() for path in outputs):
        parser.error('기존 파일을 덮어쓰지 않습니다')
    for path, content in outputs.items():
        path.write_text(content)
        print(path)


if __name__ == '__main__':
    main()
