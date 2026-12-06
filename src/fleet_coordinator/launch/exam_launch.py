"""One command starts everything: the provided world plus the coordinator.

    ros2 launch fleet_coordinator exam_launch.py [scenario:=<file>] [rviz:=false] [real_time_factor:=x]
"""
import os
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_share = get_package_share_directory('fleet_sim')
    our_share = get_package_share_directory('fleet_coordinator')

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_share, 'launch', 'world_launch.py')),
        launch_arguments={
            'scenario': LaunchConfiguration('scenario'),
            'rviz': LaunchConfiguration('rviz'),
            'real_time_factor': LaunchConfiguration('real_time_factor'),
        }.items(),
    )

    # Own process, named /coordinator. respawn=True starts a new one after a SIGKILL.
    # FLEET_RUN_ID is generated once per `ros2 launch` and shared by every respawn, so a
    # restarted coordinator finds the state file of *this* run, never one from an earlier run
    # (see fleet_coordinator/state.py).
    coordinator = Node(
        package='fleet_coordinator',
        executable='coordinator',
        name='coordinator',
        output='screen',
        emulate_tty=True,  # line-buffered logs, so nothing is lost when the process is killed
        parameters=[LaunchConfiguration('coordinator_params')],
        respawn=True,
        respawn_delay=0.5,
        additional_env={'FLEET_RUN_ID': uuid.uuid4().hex},
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario',
            default_value=os.path.join(sim_share, 'scenarios', 'fleet.yaml'),
            description='Path to a scenario YAML file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument(
            'coordinator_params',
            default_value=os.path.join(our_share, 'params', 'coordinator.yaml'),
            description='Coordinator parameters'),
        world,
        coordinator,
    ])
