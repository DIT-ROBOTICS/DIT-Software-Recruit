import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('fleet_sim')
    scenario = LaunchConfiguration('scenario')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario',
            default_value=os.path.join(share, 'scenarios', 'fleet.yaml'),
            description='Path to a scenario YAML file'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share, 'params', 'sim_params.yaml'),
            description='Simulator parameters'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'real_time_factor', default_value='1.0',
            description='Sim seconds per wall second (e.g. 5.0 to test faster)'),
        # One process: the simulator (/fleet_sim) and the job board (/job_board). No `name=`
        # here: a launch-time name remaps every node in the process to that name.
        Node(package='fleet_sim', executable='sim_node',
             output='screen',
             parameters=[params_file, {
                 'scenario': scenario,
                 'real_time_factor': ParameterValue(LaunchConfiguration('real_time_factor'),
                                                    value_type=float)}]),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'fleet.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
