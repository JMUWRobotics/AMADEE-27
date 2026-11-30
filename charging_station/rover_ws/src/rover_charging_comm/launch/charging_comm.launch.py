import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('rover_charging_comm'), 'config', 'charging_comm.yaml')
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Parameter file (broker address, rover id, timeouts, ...)'),
        Node(
            package='rover_charging_comm',
            executable='charging_comm_node',
            name='charging_comm',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
