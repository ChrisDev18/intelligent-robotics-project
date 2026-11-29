"""Phase A: the robot explores the unknown home world by itself.

    ros2 launch robot_bringup explore.launch.py                 # no humans (start here)
    ros2 launch robot_bringup explore.launch.py humans:=true    # with walking humans

No map is loaded. slam_toolbox builds the map live, Nav2 drives (planning and
obstacle avoidance on that growing map) and frontier_explorer keeps sending
the robot to the edge of the unknown until the whole house is mapped. It then
publishes True on /exploration_done and drives back to the start.

Save the finished map with:
    ros2 run robot_bringup save_map src/robot_bringup/maps/explored_map
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    pkg = get_package_share_directory('robot_bringup')
    nav2 = get_package_share_directory('nav2_bringup')

    # Same Nav2 changes as nav.launch.py, including min_range filters so the
    # manipulator arm and lifted Beta cube never paint phantom costmap obstacles.
    nav_params = RewrittenYaml(
        source_file=os.path.join(nav2, 'params', 'nav2_params.yaml'),
        param_rewrites={
            'use_sim_time': 'True',
            'laser_max_range': '10.0',
            'robot_radius': '0.21',      # a bit bigger: stay out of tight gaps
            'inflation_radius': '0.34',  # keeps 1.0 m clear doorways smooth to pass through
            'raytrace_min_range': '0.26',  # ignore LiDAR self-hits from arm/cube lift
            'obstacle_min_range': '0.26',  # prevents phantom obstacle on robot
            # Gazebo runs well below real time in WSL; allow older transforms.
            'transform_tolerance': '1.0',
            'xy_goal_tolerance': '0.5',   # exploring: close enough is fine
        },
        convert_types=True,
    )

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'robot_in_home.launch.py')),
        launch_arguments={'humans': LaunchConfiguration('humans'),
                          'guard_walkers': LaunchConfiguration('humans'),
                          'gui': LaunchConfiguration('gui')}.items(),
    )

    # Live mapping (slam_toolbox's own launcher activates its lifecycle node).
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(pkg, 'config', 'slam_toolbox.yaml'),
                          'use_sim_time': 'true'}.items(),
    )

    # Nav2 without map_server/AMCL: SLAM provides both the map and the map->odom transform.
    # Started node by node (same wiring as nav2_bringup's navigation_launch.py) so we can leave
    # out route_server and docking_server: exploration doesn't use them, and route_server can
    # hang Nav2's startup waiting for a costmap that only appears once Nav2 is active.
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nav_nodes = [
        ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_smoother', 'smoother_server', []),
        ('nav2_planner', 'planner_server', [('/map', PythonExpression([
            "'/pedestrian_guard/planning_map' if '", LaunchConfiguration('humans'),
            "'.lower() in ('true','1','yes') else '/map'"]))]),
        ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
        ('nav2_waypoint_follower', 'waypoint_follower', []),
    ]
    nav = GroupAction([
        SetParameter('use_sim_time', True),
        *[Node(package=pkg_name, executable=name, name=name, output='screen',
               parameters=[nav_params], remappings=tf_remaps + extra)
          for pkg_name, name, extra in nav_nodes],
    ])

    # Start lifecycle_manager a few seconds after the Nav2 servers so FastDDS finishes
    # matching their lifecycle service endpoints before configure/activate calls are sent.
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'bond_timeout': 10.0,
            'node_names': [n for _, n, _ in nav_nodes],
        }],
    )

    explorer = Node(
        package='robot_bringup',
        executable='frontier_explorer',
        name='frontier_explorer',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'return_home': ParameterValue(LaunchConfiguration('return_home'), value_type=bool),
                     'finish_after': 5.0}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(nav2, 'rviz', 'nav2_default_view.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('humans', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('return_home', default_value='true'),
        robot,
        TimerAction(period=10.0, actions=[slam]),
        TimerAction(period=25.0, actions=[nav, rviz]),
        TimerAction(period=30.0, actions=[lifecycle_manager]),
        # The explorer waits for /map, TF and Nav2 by itself; start it last.
        TimerAction(period=38.0, actions=[explorer]),
    ])
