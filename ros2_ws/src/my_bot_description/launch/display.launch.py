import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('my_bot_description')
    description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ',
                 os.path.join(share, 'urdf', 'my_bot.urdf.xacro')]),
        value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument(
            'static_odom', default_value='true',
            description='Publish a static odom to base_footprint transform'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_footprint'],
             condition=IfCondition(LaunchConfiguration('static_odom'))),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'view_bot.rviz')]),
    ])
