"""Gazebo empty world + TurtleBot3 Burger spawned at the origin.

    ros2 launch fxt_asmc_controller sim.launch.py            # with Gazebo window
    ros2 launch fxt_asmc_controller sim.launch.py gui:=false # headless
    ros2 launch fxt_asmc_controller sim.launch.py rviz:=true # also open RViz (preconfigured)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch = os.path.join(tb3, 'launch')
    gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    world = os.path.join(tb3, 'worlds', 'empty_world.world')
    gui = LaunchConfiguration('gui')
    rviz_cfg = os.path.join(get_package_share_directory('fxt_asmc_controller'), 'config', 'fxt.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz with config/fxt.rviz'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={'gz_args': ['-r -s -v2 ', world],
                                                   'on_exit_shutdown': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch),
                                 launch_arguments={'gz_args': '-g -v2 '}.items(),
                                 condition=IfCondition(gui)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(tb3_launch, 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(tb3_launch, 'spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': '0.0', 'y_pose': '0.0'}.items()),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
