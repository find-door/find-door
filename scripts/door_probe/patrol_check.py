"""별도 건물에서 순찰 주행·문 관측·LiDAR 지도·선택 녹화를 검사한다.

경로는 사전 정의한 개발 경로다. 문 정답은 종료 후 대응 평가에만 사용하며
검출·상태 추론·주행 정지 성공 조건으로 주입하지 않는다.
"""
import argparse
from collections import Counter
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]


def angle_error(target, current):
    return math.atan2(math.sin(target-current), math.cos(target-current))


def stages():
    """문 정답 상태나 검출 결과에 따라 수정하지 않는 고정 복도 순찰 계획."""
    result = []
    for station, y in [('south', -3.), ('north', 3.)]:
        result.append(dict(name=station+'_arrive', label='복도 '+('남쪽' if y<0 else '북쪽')+' 지점 이동',
                           kind='move', x=0., y=y, yaw=math.pi/2))
        for side, yaw in [('east', 0.), ('west', math.pi)]:
            label=('남쪽' if y<0 else '북쪽')+' · '+('우측' if side=='east' else '좌측')
            result.append(dict(name=station+'_'+side+'_turn', label=label+' 방향 탐색', kind='turn', yaw=yaw))
            result.append(dict(name=station+'_'+side+'_scan', label=label+' 문 관측', kind='scan', duration_sim_sec=7.))
        result.append(dict(name=station+'_face_corridor', label='복도 진행 방향 복귀', kind='turn', yaw=math.pi/2))
    result.append(dict(name='finish',label='복도 끝 지점 이동',kind='move',x=0.,y=4.5,yaw=math.pi/2))
    result.append(dict(name='save',label='전체 지도·문 위치 저장',kind='scan',duration_sim_sec=3.))
    return result


def revisit_stages():
    """시야 밖 상태 변경과 남쪽 문 두 차례 재방문을 사전 고정한다."""
    return [
        dict(name='revisit_open_change',label='시험 제어 · 시야 밖 남쪽 문 열기',kind='change',angle_deg=90,state='open'),
        dict(name='revisit_open_away',label='시야 밖 · 이전 닫힘 확인 이력 유지',kind='scan',duration_sim_sec=3.),
        dict(name='revisit_open_return',label='남쪽 문 재방문 주행',kind='move',x=0.,y=-3.,yaw=-math.pi/2),
        dict(name='revisit_open_face',label='남쪽 문 방향 회전',kind='turn',yaw=0.),
        dict(name='revisit_open_scan',label='재방문 · 새 열림 상태 관측',kind='scan',duration_sim_sec=7.),
        dict(name='revisit_open_leave_turn',label='문에서 떠나 복도로 회전',kind='turn',yaw=math.pi/2),
        dict(name='revisit_open_leave',label='문에서 떠나 북쪽으로 이동',kind='move',x=0.,y=3.,yaw=math.pi/2),
        dict(name='revisit_closed_change',label='시험 제어 · 시야 밖 남쪽 문 닫기',kind='change',angle_deg=0,state='closed'),
        dict(name='revisit_closed_away',label='시야 밖 · 이전 열림 확인 이력 유지',kind='scan',duration_sim_sec=3.),
        dict(name='revisit_closed_return',label='남쪽 문 두 번째 재방문 주행',kind='move',x=0.,y=-3.,yaw=-math.pi/2),
        dict(name='revisit_closed_face',label='남쪽 문 방향 회전',kind='turn',yaw=0.),
        dict(name='revisit_closed_scan',label='재방문 · 새 닫힘 상태 관측',kind='scan',duration_sim_sec=7.),
        dict(name='revisit_finish_turn',label='재방문 완료 · 복도 방향 정지',kind='turn',yaw=math.pi/2),
        dict(name='revisit_finish_wait',label='최종 이력·미관측 표시 저장',kind='scan',duration_sim_sec=3.)]


def command_for(stage, pose, speed=.35):
    """odom 좌표 오차를 몸체 Twist로 바꾼다. yaw 오차가 크면 먼저 회전한다."""
    x,y,yaw=pose
    error=angle_error(stage.get('yaw',yaw),yaw)
    if stage['kind']=='scan':return (0.,0.,0.),False
    angular=max(-.5,min(.5,1.5*error))
    if stage['kind']=='turn':return (0.,0.,angular),abs(error)<.025
    dx,dy=stage['x']-x,stage['y']-y
    distance=math.hypot(dx,dy)
    if distance<.06 and abs(error)<.04:return (0.,0.,0.),True
    if abs(error)>.15:return (0.,0.,angular),False
    gain=min(speed,.9*distance)/max(distance,1e-9)
    return ((math.cos(yaw)*dx+math.sin(yaw)*dy)*gain,
            (-math.sin(yaw)*dx+math.cos(yaw)*dy)*gain,angular),False


def directional_clearance(scan, velocity):
    """요청한 실제 몸체 이동 방향 ±25°의 유효 scan 최솟값. 미관측이면 거부."""
    vx,vy,_=velocity
    if math.hypot(vx,vy)<.005:return None
    direction=math.atan2(vy,vx)
    values=[distance for i,distance in enumerate(scan.ranges)
            if math.isfinite(distance) and scan.range_min<=distance<=scan.range_max
            and abs(angle_error(scan.angle_min+i*scan.angle_increment,direction))<=math.radians(25)]
    if len(values)<3:raise RuntimeError('이동 방향의 유효 LiDAR 표본 부족')
    return min(values)


def evaluate_observations(history, truth, alignment, maximum_distance=.45):
    """고정 초기 map←odom 정합으로 문별 최초/상태/중복을 사후 평가한다."""
    ax,ay,yaw=alignment
    expected={item['id']:(ax+math.cos(yaw)*item['center_world_xyz'][0]-math.sin(yaw)*item['center_world_xyz'][1],
                          ay+math.sin(yaw)*item['center_world_xyz'][0]+math.cos(yaw)*item['center_world_xyz'][1])
              for item in truth}
    matches={key:dict(ids=set(),fresh_states=Counter(),first_stamp_ns=None,minimum_distance_m=None)for key in expected}
    unmatched=set();seen=set()
    for row in history:
        mapping=row['door_map']
        for obj in mapping['objects']:
            key=(obj['id'],obj['last_stamp_ns'])
            if key in seen:continue
            seen.add(key)
            distance,name=min((math.dist(obj['position'][:2],xy),name)for name,xy in expected.items())
            if distance>maximum_distance:
                unmatched.add(obj['id']);continue
            record=matches[name];record['ids'].add(obj['id'])
            record['minimum_distance_m']=distance if record['minimum_distance_m']is None else min(distance,record['minimum_distance_m'])
            if record['first_stamp_ns']is None:record['first_stamp_ns']=obj['last_stamp_ns']
            age=(mapping['stamp_ns']-obj['last_stamp_ns'])/1e9
            if 0<=age<=2:record['fresh_states'][obj['state']]+=1
    results=[]
    for item in truth:
        record=matches[item['id']]
        results.append(dict(truth_id=item['id'],expected_state=item['state'],observed_ids=sorted(record['ids']),
                            fresh_state_observations=dict(record['fresh_states']),first_stamp_ns=record['first_stamp_ns'],
                            minimum_correspondence_distance_m=record['minimum_distance_m'],
                            passed=len(record['ids'])==1 and record['fresh_states'][item['state']]>=3
                            and not record['fresh_states']['closed' if item['state']=='open' else 'open']))
    all_ids=[identifier for result in results for identifier in result['observed_ids']]
    passed=all(r['passed']for r in results) and len(set(all_ids))==len(truth) and not unmatched
    return dict(passed=passed,doors=results,unmatched_ids=sorted(unmatched),
                alignment_policy='최초 map←odom 고정·Gazebo pose odom 사용, 독립 SLAM 정확도 평가 아님',
                map_from_odom_initial=alignment,maximum_correspondence_distance_m=maximum_distance)


def validate_saved_snapshot(document, map_id, current_objects):
    """저장 대기 뒤 수신 지도와 실제 파일의 ID·위치·상태를 함께 확인한다."""
    version=document.get('door_session_schema_version')
    if type(version)is not int or version not in (1,2) or document.get('memory',{}).get('map_id')!=map_id:
        raise RuntimeError('저장 문 지도의 schema/map_id 불일치')
    saved=document['memory']['objects']
    for records in [saved,current_objects]:
        if len({item['id'] for item in records})!=len(records):raise RuntimeError('저장/현재 문 ID 중복')
    saved_by_id={item['id']:item for item in saved}
    if set(saved_by_id)!={item['id'] for item in current_objects}:raise RuntimeError('저장/현재 문 목록 불일치')
    for current in current_objects:
        stored=saved_by_id[current['id']]
        if stored['position']!=current['position'] or stored['state']!=current['state']:
            raise RuntimeError('저장/현재 문 위치·상태 불일치')
        for key in ('last_confirmed_state','last_confirmed_stamp_ns'):
            if version==2 and (key not in stored or key not in current or stored[key]!=current[key]):
                raise RuntimeError('저장/현재 마지막 확인 이력 불일치')
    return dict(objects=len(saved),ids=sorted(saved_by_id),matched=True)


def validate_historical_states(mapping, evaluation):
    """이전 상태가 현재 판단처럼 채점되지 않고 마지막 확인으로 보존됐는지 검사한다."""
    objects={record['id']:record for record in mapping['objects']}
    checks=[]
    for door in evaluation['doors']:
        if len(door['observed_ids'])!=1:raise RuntimeError('마지막 확인 이력과 대응할 문 ID 부족')
        record=objects[door['observed_ids'][0]]
        if (record.get('last_confirmed_state')!=door['expected_state']
                or type(record.get('last_confirmed_stamp_ns'))is not int
                or record['last_confirmed_stamp_ns']>record['last_stamp_ns']):
            raise RuntimeError('마지막 확인 상태·관측 시각 보존 실패')
        if record.get('observation_status')!='stale' or record['state']!='unknown':
            raise RuntimeError('종료 주차 후 현재 미관측 표시 실패')
        checks.append(dict(id=record['id'],last_confirmed_state=record['last_confirmed_state'],
                           last_confirmed_stamp_ns=record['last_confirmed_stamp_ns'],
                           current_state=record['state'],observation_status=record['observation_status']))
    return dict(passed=True,doors=checks)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--scenario', choices=('straight', 'loop', 'stress'), default='straight')
    parser.add_argument('--world', type=Path)
    parser.add_argument('--manifest', type=Path)
    parser.add_argument('--detector-config',type=Path,default=ROOT/'experiments/door_probe/yolo11-live-01/detector.json')
    parser.add_argument('--recon-root',type=Path,default=Path('/home/blind/cv-middle/CV-VLM/recon-report'))
    parser.add_argument('--record',action='store_true')
    parser.add_argument('--revisit',action='store_true',help='문을 떠나 있는 동안 상태를 바꾸고 두 차례 재방문')
    parser.add_argument('--nav2', action='store_true', help='Nav2로 이동과 회전을 실행')
    parser.add_argument('--explore', action='store_true', help='SLAM의 미탐색 경계를 순회한 뒤 출발점 복귀')
    parser.add_argument('--passage-test', action='store_true', help='주행 중 문을 닫아 취소와 대체 목표를 검증')
    parser.add_argument('--max-frontiers', type=int, default=24, help='자율 탐색 목표 시도 상한')
    parser.add_argument('--timeout', type=float, help='전체 제한 시간(초). 기본값은 직선 300, 순환 900.')
    args=parser.parse_args()
    if args.timeout is None:
        args.timeout = 1400. if args.explore else 900. if args.scenario == 'loop' else 300.
    dynamic = args.explore or args.passage_test
    if args.explore and (not args.nav2 or args.revisit or args.record or args.max_frontiers < 1):
        parser.error('--explore에는 --nav2와 양수 --max-frontiers가 필요하며 --revisit/--record는 별도 시험입니다')
    if args.passage_test and (args.scenario != 'stress' or not args.nav2 or args.explore or args.revisit or args.record):
        parser.error('--passage-test에는 --scenario stress --nav2가 필요합니다')
    if args.scenario == 'loop':
        import loop_patrol
        from loop_patrol_world import WORLD_NAME as world_name
        initial_plan = loop_patrol.stages()
        revisit_plan = loop_patrol.revisit_stages()
        target_id = loop_patrol.REVISIT_TARGET
        if not args.nav2:
            parser.error('--scenario loop에는 장애물 우회를 위한 --nav2가 필요합니다')
    elif args.scenario == 'stress':
        from stress_patrol_world import TARGET as target_id, WORLD_NAME as world_name
        initial_plan = revisit_plan = []
        if not dynamic:
            parser.error('--scenario stress에는 --explore 또는 --passage-test가 필요합니다')
    else:
        world_name = 'door_patrol_v1'
        initial_plan = stages()
        revisit_plan = revisit_stages()
        target_id = 'right_lower'
    args.world = args.world or ROOT / 'src/mapping_gazebo/worlds' / f'{world_name}.sdf'
    args.manifest = args.manifest or ROOT / 'src/mapping_gazebo/config' / f'{world_name}.json'
    isolation = (os.environ.get('ROS_DOMAIN_ID'), os.environ.get('GZ_PARTITION'))
    if isolation != ('12', 'codex') and not (args.scenario == 'stress' and isolation == ('13', 'codex-stress')):
        parser.error('ROS 격리 환경이 필요합니다. 기본값은 12/codex, stress 병렬 검증은 13/codex-stress입니다')
    if args.nav2:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        try:
            get_package_share_directory('nav2_bringup')
        except PackageNotFoundError:
            parser.error('--nav2에는 ROS 2 Humble nav2_bringup 환경이 필요합니다')
    if args.output.exists():parser.error('새 출력 폴더가 필요합니다')
    args.output=args.output.resolve();args.output.mkdir(parents=True)
    truth=json.loads(args.manifest.read_text());initial_stage_count=len(initial_plan)
    plan=[] if dynamic else initial_plan+(revisit_plan if args.revisit else [])
    target=next((item for item in truth['doors'] if item['id']==target_id),None)
    if (args.revisit or args.passage_test) and target is None:
        parser.error(f'{target_id} 시험 문이 필요합니다')
    (args.output/'route-plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    source_files = [
        'src/mapping_semantic/mapping_semantic/door_map.py',
        'src/mapping_semantic/mapping_semantic/door_node.py',
        'scripts/door_probe/revisit.py',
        'scripts/door_probe/revisit_final.py',
        'scripts/demo/door_patrol_record.py',
    ]
    if args.nav2:
        source_files += ['scripts/door_probe/nav2_patrol.py', 'src/mapping_slam/launch/navigation.launch.py']
    if args.scenario == 'loop':
        source_files += ['scripts/door_probe/loop_patrol.py', 'scripts/door_probe/loop_patrol_world.py']
    if args.scenario == 'stress':
        source_files += ['scripts/door_probe/stress_patrol_world.py']
    if dynamic:
        source_files += ['scripts/door_probe/frontier_explorer.py', 'scripts/door_probe/door_route_guard.py',
                         'scripts/door_probe/exploration_metrics.py',
                         'src/mapping_semantic/mapping_semantic/door_passage.py',
                         'src/mapping_semantic/mapping_semantic/doorway.py']
    source_hashes = {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in source_files}
    harness_sha = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
    from rclpy.time import Time
    from nav_msgs.msg import Odometry,OccupancyGrid,Path as PathMsg
    from geometry_msgs.msg import Twist,PoseStamped
    from sensor_msgs.msg import Image,LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer,TransformListener,TransformException
    from cv_bridge import CvBridge
    from PIL import Image as PILImage
    from capture import stop_group,process_identity
    from revisit import assert_identity,validate_away,validate_revisit
    from revisit_final import validate_complete_history
    from mapping_semantic.door_node import correction_vector
    from mapping_semantic.core import rotation_matrix
    rclpy.init();node=Node('indoor_door_patrol',parameter_overrides=[Parameter('use_sim_time',value=True)])
    buffer=Buffer();listener=TransformListener(buffer,node);bridge=CvBridge()
    data=dict(odom=None,scan=None,grid=None,rgb=None,doors=None,detector=None,odom_at=0.,scan_at=0.,scan_count=0,map_updates=0)
    observation_history=[]
    map_id='door-patrol-'+args.output.name
    def on_odom(message):data.update(odom=message,odom_at=time.monotonic())
    def on_scan(message):data.update(scan=message,scan_at=time.monotonic(),scan_count=data['scan_count']+1)
    def on_grid(message):data.update(grid=message,map_updates=data['map_updates']+1)
    def on_doors(message):
        value=json.loads(message.data)
        if value['map_id']!=map_id:raise RuntimeError('다른 map_id 혼입')
        if value.get('epoch')!=0:raise RuntimeError('지도/시각 epoch 초기화')
        data['doors']=value
        observation_history.append(dict(wall_ns=time.time_ns(),door_map=value))
    latched=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry,'/odom',on_odom,qos_profile_sensor_data)
    node.create_subscription(LaserScan,'/scan',on_scan,qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/map',on_grid,latched)
    node.create_subscription(Image,'/camera/color/image_raw',lambda m:data.update(rgb=m),qos_profile_sensor_data)
    node.create_subscription(String,'/semantic/door_map',on_doors,latched)
    node.create_subscription(String,'/doors/detector_status',lambda m:data.update(detector=json.loads(m.data)),10)
    nav2 = None
    velocity_pub = None
    if args.nav2:
        from nav2_patrol import Nav2Patrol, NavigationFailure
        nav2 = Nav2Patrol(node)
        node.create_subscription(Twist, '/cmd_vel', lambda m: data.update(velocity=m), 10)
        node.create_subscription(PathMsg, '/plan', lambda m: data.update(planned_path=m), 10)
    else:
        velocity_pub = node.create_publisher(Twist, '/cmd_vel', 10)
    status_pub=node.create_publisher(String,'/demo/patrol_status',10)
    path_pub=node.create_publisher(PathMsg,'/demo/patrol_path',10)
    path=PathMsg();path.header.frame_id='map'
    history=[];children=[];handles=[];report=dict(status='running',base_commit='0af09bf',map_id=map_id,
        world_path=str(args.world.resolve()),world_sha256=hashlib.sha256(args.world.read_bytes()).hexdigest(),
        manifest_sha256=hashlib.sha256(args.manifest.read_bytes()).hexdigest(),stages=[],recording_requested=args.record,
        revisit_requested=args.revisit, drive_mode='nav2' if args.nav2 else 'direct', scenario=args.scenario,
        limitations=['Gazebo pose odom, 실물·독립 장소 성능 아님',
                     '현재 판단과 마지막 확인 이력 분리','문 변경은 순간 pose 제어이며 연속 경첩 회전 아님'])
    if not dynamic:
        report['limitations'].insert(0, '사전 정의 경로, 자율 프런티어 탐색 아님')
    started=time.monotonic();initial_alignment=None;traveled=0.;last_xy=None;minimum_clearance=None
    initial_objects=None;revisit_events=[];active_event=None
    navigation_process = None
    def start(name,command,environment=None):
        handle=(args.output/(name+'.log')).open('w');handles.append(handle)
        child=subprocess.Popen(command,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True,env=environment)
        children.append((name,child));report.setdefault('processes',[]).append(dict(name=name,pid=child.pid,identity=process_identity(child.pid),command=command))
        return child
    def pump(seconds=.05):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=min(.02,max(0,end-time.monotonic())))
        if time.monotonic()-started>args.timeout:raise TimeoutError('전체 순찰 시간 초과')

    def start_navigation(name):
        child = start(name, ['ros2', 'launch', 'mapping_slam', 'navigation.launch.py'])
        nav2.wait_until_active(pump, timeout_sec=60)
        return child
    def publish_command(command):
        if velocity_pub is not None:
            msg=Twist();msg.linear.x,msg.linear.y,msg.angular.z=command;velocity_pub.publish(msg)
    def pose():
        message=data['odom'];p=message.pose.pose.position
        q=message.pose.pose.orientation
        rotation=rotation_matrix([q.x,q.y,q.z,q.w])
        return [p.x,p.y,math.atan2(rotation[1,0],rotation[0,0])]
    def save_rgb(name):
        if data['rgb']is not None:PILImage.fromarray(bridge.imgmsg_to_cv2(data['rgb'],desired_encoding='rgb8')).save(args.output/name)
    def sample(stage,index):
        nonlocal traveled,last_xy
        now=node.get_clock().now().nanoseconds;p=pose()
        if last_xy is not None:traveled+=math.dist(last_xy,p[:2])
        last_xy=p[:2]
        current=dict(wall_ns=time.time_ns(),elapsed_sec=time.monotonic()-started,stage=stage['name'],odom=p,door_map=data['doors'])
        history.append(current)
        status=String();status.data=json.dumps(dict(stage=stage['name'],label=stage['label'],elapsed_sec=current['elapsed_sec'],robot_odom=p,
            route_index=index,route_count=len(plan),status='running'),ensure_ascii=False);status_pub.publish(status)
        try:
            msg=data['odom'];when=Time.from_msg(msg.header.stamp)
            tf=buffer.lookup_transform('map','base_footprint',when).transform
            position=PoseStamped();position.header.frame_id='map';position.header.stamp=msg.header.stamp
            position.pose.position.x=tf.translation.x;position.pose.position.y=tf.translation.y
            position.pose.orientation=tf.rotation
            if not path.poses or math.dist([path.poses[-1].pose.position.x,path.poses[-1].pose.position.y],[tf.translation.x,tf.translation.y])>.03:
                path.poses.append(position)
            path.header.stamp=msg.header.stamp;path_pub.publish(path)
        except TransformException:report['path_tf_waits']=report.get('path_tf_waits',0)+1
        return now

    def map_pose(odom):
        ax, ay, yaw = correction_vector(buffer.lookup_transform('map', 'odom', Time()).transform)
        x, y, heading = odom
        return ax + math.cos(yaw)*x - math.sin(yaw)*y, ay + math.sin(yaw)*x + math.cos(yaw)*y, heading+yaw

    def localization_fresh():
        try:
            header = buffer.lookup_transform('map', 'base_footprint', Time()).header
        except TransformException:
            return False
        age = node.get_clock().now().nanoseconds - Time.from_msg(header.stamp).nanoseconds
        return -1_000_000_000 <= age <= 1_500_000_000

    def execute(stage, on_tick=None, timeout_sec=70):
        from door_route_guard import blocked_door_ahead

        nonlocal minimum_clearance
        print(f'자율 탐색 {stage["name"]}', flush=True)
        result = dict(stage, begin_odom=pose())
        report['stages'].append(result)
        data['planned_path'] = None
        data['velocity'] = None
        deadline = time.monotonic() + timeout_sec
        check_tf_at = time.monotonic() + .4
        try:
            if stage['kind'] == 'move' and not localization_fresh():
                result['localization_stale'] = True
                raise NavigationFailure('최신 SLAM 좌표 변환을 받지 못했습니다')
            nav2.begin(stage, pose(), (0., 0., 0.), result)
            while True:
                pump(.05)
                sample(stage, len(report['stages']) - 1)
                if time.monotonic()-data['odom_at']>2 or time.monotonic()-data['scan_at']>2:
                    raise RuntimeError('자율 탐색 중 odom/scan 수신 정지')
                if stage['kind'] == 'move' and time.monotonic() >= check_tf_at:
                    if not localization_fresh():
                        result['localization_stale'] = True
                        raise NavigationFailure('SLAM 좌표 갱신이 지연되어 이동을 중지합니다')
                    check_tf_at = time.monotonic() + .4
                path_msg = data.get('planned_path')
                if on_tick is not None:
                    on_tick(result, path_msg)
                if stage['kind'] == 'move' and path_msg is not None and path_msg.header.frame_id == 'map':
                    points = [(point.pose.position.x, point.pose.position.y) for point in path_msg.poses]
                    door_id = blocked_door_ahead(map_pose(pose())[:2], points, data['doors']['objects'])
                    if door_id is not None:
                        result['blocked_door'] = door_id
                        raise NavigationFailure('경로 앞 문이 닫혔거나 개구부가 좁습니다')
                velocity = data.get('velocity')
                clearance = directional_clearance(data['scan'], (
                    velocity.linear.x, velocity.linear.y, velocity.angular.z)) if velocity else None
                if clearance is not None:
                    minimum_clearance = clearance if minimum_clearance is None else min(minimum_clearance, clearance)
                    if clearance < .38:
                        result['scan_blocked'] = True
                        raise NavigationFailure('전방 장애물로 목표 취소')
                if nav2.finished(result):
                    result['outcome'] = 'succeeded'
                    break
                if time.monotonic() > deadline:
                    raise NavigationFailure('목표별 제한 시간 초과')
        except NavigationFailure as exc:
            nav2.cancel_and_wait(pump)
            result.update(outcome='skipped', reason=str(exc))
        result['end_odom'] = pose()
        return result

    def explore():
        nonlocal navigation_process
        import numpy as np
        from frontier_explorer import Grid, select_frontier

        start_odom = pose()
        first_grid = Grid.from_message(data['grid'])
        known_before = float(np.count_nonzero(first_grid.cells >= 0) * first_grid.resolution**2)
        mission = report['exploration'] = dict(known_area_start_m2=known_before, attempts=[])
        exclusions = []

        def observe(label, directions):
            heading = pose()[2]
            for step in directions:
                execute(dict(name=label+str(step), label='카메라 방향 탐색',
                             kind='turn', yaw=heading+step*math.pi/2))
                pump(1.7)

        def refresh_localization(label):
            if localization_fresh():
                return True
            observe(label, (1, 2))
            return localization_fresh()

        observe('start_observe_', (1, 2, 3, 4))
        for index in range(args.max_frontiers):
            if not refresh_localization(f'localization_refresh_{index}_'):
                mission['stop_reason'] = 'localization_unavailable'
                break
            grid = Grid.from_message(data['grid'])
            current = map_pose(pose())
            goal = select_frontier(grid, current, exclusions)
            if goal is None:
                mission['stop_reason'] = 'no_selectable_frontier'
                break
            exclusions.append((goal['x'], goal['y']))
            distance = math.dist(current[:2], (goal['x'], goal['y']))
            frontier_timeout = max(28., min(95., 22. + 2*distance/.18))
            result = execute(dict(goal, name=f'frontier_{index+1}', label='미탐색 경계로 이동', kind='move'),
                             timeout_sec=frontier_timeout)
            mission['attempts'].append(result)
            if result['outcome'] == 'succeeded':
                observe(f'frontier_{index+1}_observe_', (1, -1))
        else:
            mission['stop_reason'] = 'goal_limit'
        return_distance = math.dist(start_odom[:2], pose()[:2])
        return_timeout = max(100., min(240., 40. + return_distance/.10))

        def return_home(name):
            x, y, yaw = map_pose(start_odom)
            return execute(dict(name=name, label='출발점 복귀', kind='move', x=x, y=y, yaw=yaw),
                           timeout_sec=return_timeout)

        result = dict(outcome='skipped', reason='최신 SLAM 좌표를 받지 못했습니다')
        if refresh_localization('return_localization_refresh_'):
            result = return_home('return_to_start')
            if result.get('scan_blocked'):
                x, y, _ = pose()
                execute(dict(name='turn_for_return', label='복귀 방향으로 제자리 회전', kind='turn',
                             yaw=math.atan2(start_odom[1]-y, start_odom[0]-x)))
                if refresh_localization('return_retry_refresh_'):
                    result = return_home('return_to_start_retry')
            elif result.get('localization_stale') and refresh_localization('return_retry_refresh_'):
                result = return_home('return_to_start_retry')
            if result['outcome'] != 'succeeded' and localization_fresh():
                # 분리된 Nav2 노드의 TF 버퍼가 갱신되지 않는 경우 SLAM과 문 지도는 계속 유지한다.
                mission['navigation_restart'] = dict(reason=result.get('reason'), stopped_odom=pose())
                stop_group(navigation_process)
                pump(.7)
                navigation_process = start_navigation('nav2-return-recovery')
                if refresh_localization('restarted_localization_'):
                    result = return_home('return_after_navigation_restart')
        final_grid = Grid.from_message(data['grid'])
        mission['known_area_end_m2'] = float(np.count_nonzero(final_grid.cells >= 0) * final_grid.resolution**2)
        mission['return_error_m'] = math.dist(start_odom[:2], pose()[:2])
        mission['returned'] = result['outcome'] == 'succeeded' and mission['return_error_m'] <= .30
        mission['passed'] = mission['returned'] and any(
            attempt['outcome'] == 'succeeded' for attempt in mission['attempts'])

    def passage_trial():
        base = pose()
        door_x, door_y, _ = target['center_world_xyz']
        target_map = map_pose((door_x, door_y, 0.))[:2]
        trial = report['passage_trial'] = {}
        deadline = time.monotonic() + 22
        opened = None
        while time.monotonic() < deadline:
            pump(.1)
            mapping = data['doors']
            opened = next((item for item in mapping['objects']
                           if math.dist(item['position'][:2], target_map) < .45
                           and item.get('passage') == 'passable'), None)
            if opened and len(mapping['objects']) == 2 and mapping['counters'].get('multi_door_frames'):
                break
        else:
            raise RuntimeError('동시 검출 문 2개와 열린 문의 통과 가능 폭을 확인하지 못했습니다')
        trial['before'] = deepcopy(mapping)
        eval_before = evaluate_observations(observation_history, truth['doors'], initial_alignment)
        save_rgb('simultaneous-doors.png')
        # 열린 문 앞까지 가서 SLAM이 문을 통과하는 자유 공간을 실제로 관측하도록 한다.
        x, y, yaw = map_pose((door_x-1.5, door_y, 0.))
        staging = execute(dict(name='approach_viewpoint', label='문 앞 관측 지점',
                               kind='move', x=x, y=y, yaw=yaw))
        if staging['outcome'] != 'succeeded':
            raise RuntimeError('열린 문 앞 관측 지점으로 이동하지 못했습니다')
        pump(3.)
        approach_start = pose()
        x, y, yaw = map_pose((door_x+1.6, door_y, 0.))

        def close_after_moving(_result, path_msg):
            if 'closure' in trial or path_msg is None or pose()[0] < approach_start[0] + .32:
                return
            hx, hy, hz = target['hinge_world_xyz']
            angle = target['wall_yaw_rad']
            request = (f'name: {json.dumps(target["leaf_model"])}, position: {{x: {hx}, y: {hy}, z: {hz}}}, '
                       f'orientation: {{z: {math.sin(angle/2)}, w: {math.cos(angle/2)}}}')
            command = ['gz', 'service', '-s', f'/world/{truth["world_name"]}/set_pose',
                       '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                       '--timeout', '1500', '--req', request]
            stamp = node.get_clock().now().nanoseconds
            robot = pose()
            response = subprocess.run(command, capture_output=True, text=True, timeout=2.5)
            if response.returncode or 'data: true' not in response.stdout:
                raise RuntimeError('접근 중 Gazebo 문 닫기 실패')
            trial['closure'] = dict(stamp_ns=stamp, robot_odom=robot, response=response.stdout)

        attempted = execute(dict(name='approach_open_door', label='열린 문 너머로 이동',
                                 kind='move', x=x, y=y, yaw=yaw), on_tick=close_after_moving)
        approach_positions = [row['odom'][0] for row in history if row['stage'] == attempted['name']]
        if ('closure' not in trial or attempted['outcome'] != 'skipped' or not approach_positions
                or max(approach_positions) >= door_x - .25):
            raise RuntimeError('닫힌 문 앞 정지 또는 통과 목표 취소 실패')
        trial.update(door_id=opened['id'], width_m=opened['clear_width_m'],
                     stopped_odom=pose(), skipped_goal=attempted)
        save_rgb('closed-door-stop.png')
        x, y, yaw = map_pose(base)
        fallback = execute(dict(name='alternate_return', label='대체 목표로 출발점 복귀',
                                kind='move', x=x, y=y, yaw=yaw))
        trial['return_error_m'] = math.dist(base[:2], pose()[:2])
        if fallback['outcome'] != 'succeeded' or trial['return_error_m'] > .30:
            raise RuntimeError('통과 목표 취소 후 대체 목적지 복귀 실패')
        px, py, _ = pose()
        facing = execute(dict(name='closed_door_view', label='닫힌 문 쪽으로 카메라 회전',
                              kind='turn', yaw=math.atan2(door_y-py, door_x-px)))
        if facing['outcome'] != 'succeeded':
            raise RuntimeError('닫힌 문을 다시 볼 방향으로 회전하지 못했습니다')
        # Nav2의 복구 회전 뒤에는 카메라가 문을 볼 수 있는 출발 관측점에서 같은 ID를 확인한다.
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            pump(.1)
            closed = next((item for item in data['doors']['objects']
                           if item['id'] == opened['id'] and item['last_confirmed_state'] == 'closed'
                           and item['last_confirmed_stamp_ns'] > trial['closure']['stamp_ns']), None)
            if closed is not None:
                break
        else:
            raise RuntimeError('닫히기 전후 동일한 문 ID로 상태 전이를 확인하지 못했습니다')
        trial.update(closed=closed, passed=True)
        save_rgb('closed-door-reobserved.png')
        report['initial_passage_evaluation'] = eval_before
    try:
        pump(.8)
        if node.count_publishers('/clock'):raise RuntimeError('기존 /clock 발행자 있음')
        spawn=truth['spawn']
        start('simulation',['ros2','launch','mapping_slam','simulation.launch.py','gui:=false','world:='+str(args.world.resolve()),
            f'x:={spawn["x"]}',f'y:={spawn["y"]}',f'yaw:={spawn["yaw"]}'])
        start('doors',['ros2','launch','mapping_semantic','live_doors.launch.py','recon_root:='+str(args.recon_root.resolve()),
            f'reobserve_known_doors:={str(args.passage_test).lower()}','map_id:='+map_id,
            'detector_config:='+str(args.detector_config.resolve()),'output_path:='+str(args.output/'doors.json')])
        deadline=time.monotonic()+80
        while time.monotonic()<deadline:
            pump(.1)
            if all(data.get(key)is not None for key in ['odom','scan','grid','rgb','doors','detector']):
                try:initial_alignment=correction_vector(buffer.lookup_transform('map','odom',Time()).transform)
                except TransformException:continue
                break
        else:raise TimeoutError('SLAM·센서·검출 초기화 시간 초과')
        if math.dist(pose()[:2],[spawn['x'],spawn['y']])>.08:raise RuntimeError('스폰과 초기 Gazebo pose odom 불일치')
        report['initial_odom']=pose();report['initial_door_map']=data['doors']
        if data['doors']['objects'] and not dynamic:raise RuntimeError('빈 문 지도에서 시작하지 못함')
        if nav2:
            navigation_process = start_navigation('nav2')
        if args.explore:
            explore()
        if args.passage_test:
            passage_trial()
        if args.record:
            env=os.environ.copy();env['DISPLAY']=':92'
            start('xephyr',['Xephyr',':92','-screen','1920x840','-ac','-noreset','-nolisten','tcp'])
            pump(1.)
            env['GZ_SIM_RESOURCE_PATH']='/home/blind/worker_following_ws/install/wf_gazebo/share'
            start('gazebo-gui',['gz','sim','-g','--gui-config',str(ROOT/'scripts/demo/door_patrol_gui.config')],env)
            start('rviz',['rviz2','-d',str(ROOT/'scripts/demo/door_patrol.rviz'),'--ros-args','-p','use_sim_time:=true'],env)
            pump(8.)
            start('recorder',['/usr/bin/python3',str(ROOT/'scripts/demo/door_patrol_record.py'),'--output-dir',str(args.output),
                '--expected-map-id',map_id,'--display',':92','--fps','10','--timeout',str(args.timeout),
                '--stop-file',str(args.output/'recording-stop')],env)
            ready=time.monotonic()+30
            while not (args.output/'recording-ready.json').exists() and time.monotonic()<ready:pump(.1)
            if not (args.output/'recording-ready.json').exists():raise RuntimeError('녹화 준비 실패')
        for index,stage in enumerate(plan):
            print(f'{index+1}/{len(plan)} {stage["label"]} pose={pose()}',flush=True)
            begin=node.get_clock().now().nanoseconds;stage_start=time.monotonic()
            result=dict(stage,begin_sim_ns=begin,begin_odom=pose(),begin_objects=data['doors']['objects'])
            report['stages'].append(result)
            if stage['kind']=='change':
                publish_command((0.,0.,0.));sample(stage,index)
                original=next(item for item in report['initial_patrol_evaluation']['doors'] if item['truth_id']==target['id'])
                identifier=original['observed_ids'][0]
                before=deepcopy(next(obj for obj in data['doors']['objects'] if obj['id']==identifier))
                if before['state']!='unknown' or before['observation_status']!='stale':
                    raise RuntimeError('시야 밖 변경 전에 대상 문 관측이 만료되지 않았습니다')
                # 배치 정답은 이 제어/시야 밖 증명에만 사용하며 검출·상태 노드에 전달하지 않는다.
                sensor_stamp=data['rgb'].header.stamp;when=Time.from_msg(sensor_stamp)
                deadline=time.monotonic()+5
                while True:
                    try:camera=buffer.lookup_transform('odom','camera_color_optical_frame',when).transform;break
                    except TransformException:
                        if time.monotonic()>deadline:raise RuntimeError('시야 밖 증명용 관측 시각 TF 없음')
                        pump(.05)
                t,q=camera.translation,camera.rotation
                camera_rotation=rotation_matrix([q.x,q.y,q.z,q.w])
                camera_point=camera_rotation.T@[target['center_world_xyz'][0]-t.x,
                    target['center_world_xyz'][1]-t.y,1.-t.z]
                if camera_point[2]>=0:raise RuntimeError('대상 문이 카메라 뒤에 있지 않습니다')
                yaw=target['wall_yaw_rad']-math.radians(stage['angle_deg'])
                hx,hy,hz=target['hinge_world_xyz']
                request=(f'name: {json.dumps(target["leaf_model"])}, position: {{x: {hx}, y: {hy}, z: {hz}}}, '
                         f'orientation: {{z: {math.sin(yaw/2)}, w: {math.cos(yaw/2)}}}')
                command=['gz','service','-s',f'/world/{truth["world_name"]}/set_pose',
                         '--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000','--req',request]
                active_event=dict(expected_state=stage['state'],before=before,changed_sim_ns=node.get_clock().now().nanoseconds,
                    history_start=len(observation_history),command=command,
                    camera_out_of_view=dict(optical_point=camera_point.tolist(),
                        rgb_stamp_ns=sensor_stamp.sec*1_000_000_000+sensor_stamp.nanosec,robot_odom=pose()))
                revisit_events.append(active_event)
                controlled=subprocess.run(command,capture_output=True,text=True,timeout=8)
                active_event.update(returncode=controlled.returncode,stdout=controlled.stdout,stderr=controlled.stderr)
                if controlled.returncode or 'data: true' not in controlled.stdout:raise RuntimeError('시야 밖 문 제어 실패')
                pump(.2)
                result.update(end_sim_ns=node.get_clock().now().nanoseconds,end_odom=pose(),end_objects=data['doors']['objects'])
                continue
            if nav2 and stage['kind'] in ('move', 'turn'):
                nav2.begin(stage, pose(), initial_alignment, result)
            while True:
                pump(.05)
                if time.monotonic()-data['odom_at']>2 or time.monotonic()-data['scan_at']>2:raise RuntimeError('odom/scan 수신 정지')
                now=sample(stage,index)
                if data['doors'].get('epoch')!=0:raise RuntimeError('주행 중 지도/시각 epoch 초기화')
                if stage['kind']=='scan':
                    command=(0.,0.,0.);done=(now-begin)/1e9>=stage['duration_sim_sec']
                elif nav2:
                    done = nav2.finished(result)
                    velocity = data.get('velocity')
                    command = ((velocity.linear.x, velocity.linear.y, velocity.angular.z)
                               if velocity is not None else (0., 0., 0.))
                else:
                    command,done=command_for(stage,pose())
                clearance=directional_clearance(data['scan'],command)
                if clearance is not None:
                    minimum_clearance=clearance if minimum_clearance is None else min(minimum_clearance,clearance)
                    if clearance<.5:raise RuntimeError('주행 방향 LiDAR 장애물 거리 0.5m 미만')
                publish_command((0.,0.,0.)if done else command)
                if done:break
                stage_limit = 110 if args.scenario == 'loop' else 65
                if time.monotonic()-stage_start>stage_limit:raise TimeoutError('개별 경로 단계 시간 초과')
            result.update(end_sim_ns=node.get_clock().now().nanoseconds,end_odom=pose(),end_objects=data['doors']['objects'])
            if args.scenario == 'loop' and stage['name'] == loop_patrol.DETOUR_STAGE:
                report['detour'] = loop_patrol.evaluate_detour(history, result)
                if not report['detour']['passed']:
                    raise RuntimeError('Nav2 중앙 장애물 우회 검증 실패')
            if stage['kind']=='scan':save_rgb(stage['name']+'-rgb.png')
            pump(.15)
            if args.revisit and index==initial_stage_count-1:
                report['initial_patrol_evaluation']=evaluate_observations(observation_history,truth['doors'],initial_alignment)
                if not report['initial_patrol_evaluation']['passed']:raise RuntimeError('재방문 전 네 문 최초 확인 실패')
                report['initial_historical_state_check']=validate_historical_states(data['doors'],report['initial_patrol_evaluation'])
                initial_objects=deepcopy(data['doors']['objects'])
            if args.revisit and stage['name'] in ('revisit_open_away','revisit_closed_away'):
                maps=[row['door_map']for row in observation_history[active_event['history_start']:]]
                active_event['away_check']=validate_away(active_event['before'],maps,initial_objects)
                active_event['away_history_end']=len(observation_history)
            if args.revisit and stage['name'] in ('revisit_open_scan','revisit_closed_scan'):
                maps=[row['door_map']for row in observation_history[active_event['history_start']:]]
                active_event['evaluation']=validate_revisit(active_event['before'],maps,active_event['expected_state'],
                    active_event['changed_sim_ns'],initial_objects)
                active_event['history_end']=len(observation_history)
        publish_command((0.,0.,0.));pump(.3)
        report.update(travel_distance_odom_m=traveled,minimum_directional_clearance_m=minimum_clearance,
            scan_count=data['scan_count'],map_updates=data['map_updates'],clock_publishers=node.count_publishers('/clock'),
            map_publishers=[v.node_name for v in node.get_publishers_info_by_topic('/map')],
            final_door_map=data['doors'],final_detector=data['detector'],final_odom=pose())
        client=node.create_client(Trigger,'/semantic/doors/save')
        if not client.wait_for_service(timeout_sec=5):raise RuntimeError('저장 서비스 없음')
        future=client.call_async(Trigger.Request());deadline=time.monotonic()+5
        while not future.done() and time.monotonic()<deadline:pump(.05)
        saved=future.result()if future.done()else None
        report['save_response']=dict(success=saved.success,message=saved.message)if saved else None
        if not saved or not saved.success:raise RuntimeError('문 지도 저장 실패')
        # 저장 응답을 기다리며 수신한 관측도 최종 평가에 반드시 포함한다.
        report['final_door_map']=data['doors']
        report['final_detector']=data['detector']
        if args.revisit:
            assert_identity(initial_objects,[row['door_map']for row in observation_history
                            if row['door_map']['stamp_ns']>=report['stages'][initial_stage_count-1]['end_sim_ns']])
            if len(revisit_events)!=2 or any(not event.get('evaluation',{}).get('passed') for event in revisit_events):
                raise RuntimeError('두 재방문 상태 전이 검증 실패')
            report['evaluation']=report['initial_patrol_evaluation']
            report['revisit']=dict(passed=True,target_truth_id=target['id'],events=revisit_events,
                identity_preserved=True,initial_objects=initial_objects)
            report['revisit']['complete_history_check']=validate_complete_history(initial_objects,revisit_events,observation_history)
        elif args.passage_test:report['evaluation']=report['initial_passage_evaluation']
        else:report['evaluation']=evaluate_observations(observation_history,truth['doors'],initial_alignment)
        report['saved_snapshot_check']=validate_saved_snapshot(json.loads((args.output/'doors.json').read_text()),map_id,data['doors']['objects'])
        if not dynamic:
            report['historical_state_check']=validate_historical_states(data['doors'],report['evaluation'])
        grid=data['grid']
        import numpy as np
        np.save(args.output/'occupancy.npy',np.asarray(grid.data,dtype=np.int8).reshape(grid.info.height,grid.info.width),allow_pickle=False)
        report['map_metadata']=dict(width=grid.info.width,height=grid.info.height,resolution=grid.info.resolution,
            origin=[grid.info.origin.position.x,grid.info.origin.position.y])
        if dynamic:
            from exploration_metrics import door_metrics, surveyed_area
            from frontier_explorer import Grid
            report['metrics'] = dict(
                doors=door_metrics(report['evaluation']),
                map=surveyed_area(Grid.from_message(grid), initial_alignment, args.world,
                                  truth['bounds']['building']),
            )
            if args.passage_test:
                overall = door_metrics(evaluate_observations(observation_history, truth['doors'],
                                                              initial_alignment))
                report['metrics']['door_registration_after_trial'] = {
                    key: overall[key] for key in ('matched_doors', 'reference_doors', 'false_positives',
                                                  'detection_precision', 'detection_recall')
                }
        if not dynamic:
            if not report['evaluation']['passed']:raise RuntimeError('문별 사후 평가 실패: 누락·중복·상태 근거 부족')
            if traveled<8.8:raise RuntimeError('실제 주행 거리 부족')
        if report['clock_publishers']!=1 or report['map_publishers']!=['slam_toolbox']:raise RuntimeError('지도·clock 발행자 수 오류')
        if nav2:
            motion_stages = [stage for stage in report['stages'] if stage['kind'] in ('move', 'turn')]
            if not dynamic and any('nav2_status' not in stage for stage in motion_stages):
                raise RuntimeError('Nav2 액션 결과가 없는 이동·회전 단계가 있습니다')
            report['nav2_targets_succeeded'] = sum(stage.get('nav2_status') == 4 for stage in motion_stages)
        if args.explore and not report['exploration']['passed']:
            raise RuntimeError('자율 탐색 이동 또는 출발점 복귀 검증 실패')
        report['status']='complete'
    except BaseException as exc:
        report.update(status='failed',error=f'{type(exc).__name__}: {exc}',last_odom=pose()if data['odom']else None,
            final_door_map=data['doors'],final_detector=data['detector'])
        if args.revisit:report['revisit']=dict(passed=False,target_truth_id=target['id'],events=revisit_events)
        elif initial_alignment is not None:report['evaluation']=evaluate_observations(observation_history,truth['doors'],initial_alignment)
        save_rgb('failure-rgb.png')
        raise
    finally:
        previous_sigint=signal.signal(signal.SIGINT,signal.SIG_IGN)
        publish_command((0.,0.,0.))
        if nav2:
            try:
                nav2.cancel()
            except Exception as exc:
                report.setdefault('cleanup_errors', []).append(f'Nav2 목표 해제: {exc}')
        (args.output/'recording-stop').touch()
        for name,child in children:
            if name=='recorder':
                try:child.wait(timeout=15)
                except subprocess.TimeoutExpired:report.setdefault('cleanup_errors',[]).append('녹화 종료 지연')
                report['recorder_returncode']=child.poll()
        for name,child in reversed(children):
            try:stop_group(child)
            except Exception as exc:report.setdefault('cleanup_errors',[]).append(name+': '+str(exc))
        for handle in handles:handle.close()
        report['process_returncodes']={name:child.poll()for name,child in children}
        if data['detector']:
            pgid=data['detector'].get('worker_pgid')
            if isinstance(pgid,int):
                try:os.killpg(pgid,0)
                except ProcessLookupError:report['worker_group_gone']=True
                else:report.setdefault('cleanup_errors',[]).append('검출 worker 그룹 남음')
        if report.get('cleanup_errors') or (args.record and report.get('recorder_returncode')!=0):report['status']='failed'
        report['elapsed_wall_sec']=time.monotonic()-started
        report['harness_sha256'] = harness_sha
        report['source_sha256'] = source_hashes
        (args.output/'check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        (args.output/'history.json').write_text(json.dumps(history,ensure_ascii=False,indent=2)+'\n')
        (args.output/'observation-history.json').write_text(json.dumps(observation_history,ensure_ascii=False,indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT,previous_sigint)
    if report['status']!='complete':raise RuntimeError('순찰/녹화 정리 검증 실패')


if __name__=='__main__':main()
