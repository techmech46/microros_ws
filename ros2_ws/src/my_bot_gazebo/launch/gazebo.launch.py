import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description_share = get_package_share_directory('my_bot_description')
    gazebo_share = get_package_share_directory('my_bot_gazebo')
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ',
                 os.path.join(description_share, 'urdf', 'my_bot.urdf.xacro')]),
        value_type=str)
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', os.path.join(gazebo_share, 'worlds', 'empty_world.sdf')],
            }.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', '/robot_description', '-name', 'my_bot', '-z', '0.005'],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': os.path.join(gazebo_share, 'config', 'gz_bridge.yaml')}],
             output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(description_share, 'rviz', 'view_bot.rviz')],
             parameters=[{'use_sim_time': True}]),
    ])
