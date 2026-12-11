import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('actuator_controller'), 'config', 'actuator_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='parameter file'),
        DeclareLaunchArgument('port_name', default_value='/dev/actuator_controller',
                              description='USB CDC device of the controller'),
        Node(
            package='actuator_controller',
            executable='actuator_controller_node',
            name='actuator_controller',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('config'),
                        {'port_name': LaunchConfiguration('port_name')}],
        ),
    ])
