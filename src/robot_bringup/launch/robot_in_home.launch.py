"""Spawn the TurtleBot3 Manipulation robot (robot_bringup) in the home world.

    ros2 launch robot_bringup robot_in_home.launch.py                  # with walking humans
    ros2 launch robot_bringup robot_in_home.launch.py humans:=false    # no humans (for SLAM)
    ros2 launch robot_bringup robot_in_home.launch.py gui:=false       # headless
    ros2 launch robot_bringup robot_in_home.launch.py world:=home_tasks.sdf   # task practice world

The Gazebo server and GUI run as two separate processes, so the robot's GPU
lidar and RGB-D camera don't share an Ogre2 renderer with the GUI window.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _robot(context, *args, **kwargs):
    humans = LaunchConfiguration('humans').perform(context).lower() in ('true', '1', 'yes')
    world_name = LaunchConfiguration('world').perform(context) or (
        'home.sdf' if humans else 'home_no_humans.sdf')
    pkg_share = get_package_share_directory('robot_bringup')
    world = os.path.join(pkg_share, 'worlds', world_name)
    bringup = os.path.join(pkg_share, 'launch', 'simulation.launch.py')
    # simulation.launch.py passes `world` into gz_args, so "-s" starts only the server.
    guarded = (humans and world_name == 'home.sdf' and
               LaunchConfiguration('guard_walkers').perform(context).lower() in ('true', '1', 'yes'))
    guard = [Node(
        package='robot_bringup',
        executable='pedestrian_guard',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'spawn_x': float(LaunchConfiguration('x_pose').perform(context)),
            'spawn_y': float(LaunchConfiguration('y_pose').perform(context)),
        }],
    )] if guarded else []
    return guard + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(bringup),
        launch_arguments={
            'world': f'{world} -s',
            'base_command': '/pedestrian_guard/base_cmd' if guarded else '/cmd_vel',
            'x_pose': LaunchConfiguration('x_pose').perform(context),
            'y_pose': LaunchConfiguration('y_pose').perform(context),
            'start_rviz': LaunchConfiguration('start_rviz').perform(context),
        }.items(),
    )]


def generate_launch_description():
    gui = ExecuteProcess(cmd=['gz', 'sim', '-g'], output='screen',
                         condition=IfCondition(LaunchConfiguration('gui')))
    return LaunchDescription([
        DeclareLaunchArgument('guard_walkers', default_value='false'),
        DeclareLaunchArgument('humans', default_value='true'),
        DeclareLaunchArgument('world', default_value='',
                              description='World file in robot_bringup/worlds; overrides humans'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='false'),
        DeclareLaunchArgument('x_pose', default_value='19.21'),
        DeclareLaunchArgument('y_pose', default_value='0.79'),
        OpaqueFunction(function=_robot),
        TimerAction(period=12.0, actions=[gui]),
    ])
