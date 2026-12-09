"""
Assembly in Gazebo + RViz, with the docked structure moved after round 1.

    ros2 launch msrr_control shift_test.launch.py
    ros2 launch msrr_control shift_test.launch.py angle:=30 dx:=0.0 dy:=0.08 after_round:=1

Starts algo_sim.launch.py (Gazebo, algo_node, RViz) and the shift_test node.
When round `after_round` is done, shift_test moves the root and every module docked
so far as one block: rotate `angle` deg about the root, then shift (dx, dy) m.
algo_node should log `structure moved ...: re-anchoring` and the later rounds still
dock onto the moved structure. At `assembly finished` shift_test prints each
module's final pose relative to the root next to its target slot.
gui:=false / rviz:=false run without windows.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def generate_launch_description():
    share = FindPackageShare('msrr_control')
    arg = LaunchConfiguration
    # same target shape as algo_node (its yaml is keyed by node name, so read it here)
    with open(os.path.join(get_package_share_directory('msrr_control'),
                           'config', 'algo_sim.yaml')) as f:
        algo = yaml.safe_load(f)['algo_node']['ros__parameters']

    return LaunchDescription([
        DeclareLaunchArgument('num_modules', default_value='3'),
        DeclareLaunchArgument('angle', default_value='20.0', description='rotation [deg]'),
        DeclareLaunchArgument('dx', default_value='0.05', description='shift x [m]'),
        DeclareLaunchArgument('dy', default_value='-0.04', description='shift y [m]'),
        DeclareLaunchArgument('after_round', default_value='1',
                              description='move the structure when this round is done'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([share, 'launch', 'algo_sim.launch.py'])),
            launch_arguments={
                'num_modules': arg('num_modules'),
                'gui': arg('gui'),
                'rviz': arg('rviz'),
            }.items(),
        ),
        Node(
            package='msrr_control',
            executable='shift_test',
            parameters=[
                {
                    'use_sim_time': True,
                    'connections': algo['connections'],
                    'module_width': algo['module_width'],
                    'num_modules': ParameterValue(arg('num_modules'), value_type=int),
                    'angle': ParameterValue(arg('angle'), value_type=float),
                    'dx': ParameterValue(arg('dx'), value_type=float),
                    'dy': ParameterValue(arg('dy'), value_type=float),
                    'after_round': ParameterValue(arg('after_round'), value_type=int),
                },
            ],
            output='screen',
        ),
    ])
