"""Gazebo의 slam_toolbox 위에서 Nav2 주행 노드만 실행한다."""

from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
import yaml


def setup(_context):
    bringup = Path(get_package_share_directory('nav2_bringup'))
    defaults = yaml.safe_load((bringup / 'params' / 'nav2_params.yaml').read_text())
    for name in ('bt_navigator', 'behavior_server'):
        defaults[name]['ros__parameters']['robot_base_frame'] = 'base_footprint'
    for name in ('local_costmap', 'global_costmap'):
        defaults[name][name]['ros__parameters']['robot_base_frame'] = 'base_footprint'

    planner = defaults['planner_server']['ros__parameters']['GridBased']
    planner.update(allow_unknown=False, tolerance=.08)
    controller = defaults['controller_server']['ros__parameters']
    controller['general_goal_checker'].update(xy_goal_tolerance=.08, yaw_goal_tolerance=.08)
    controller['progress_checker'].update(
        required_movement_radius=.25, movement_time_allowance=15.)
    # 반대 방향 목표에는 제자리에서 경로 방향을 먼저 맞춘 뒤 DWB로 추종한다.
    controller['FollowPath'].update(
        plugin='nav2_rotation_shim_controller::RotationShimController',
        primary_controller='dwb_core::DWBLocalPlanner',
        rotate_to_heading_angular_vel=.5,
        xy_goal_tolerance=.08,
        max_vel_theta=.5,
    )
    defaults['behavior_server']['ros__parameters'].update(
        max_rotational_vel=.5, min_rotational_vel=.15)

    directory = TemporaryDirectory(prefix='find-door-nav2-')
    params = Path(directory.name) / 'nav2.yaml'
    params.write_text(yaml.safe_dump(defaults))

    def cleanup(_context):
        directory.cleanup()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch' / 'navigation_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_composition': 'False',
                'params_file': str(params),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
