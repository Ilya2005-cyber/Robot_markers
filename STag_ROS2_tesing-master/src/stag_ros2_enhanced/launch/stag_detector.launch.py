"""
Launch file for STag marker detector node
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for STag detector"""
    
    # Get package directory
    pkg_share = FindPackageShare('stag_ros2_enhanced')
    
    # Declare launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            pkg_share,
            'config',
            'detector_params.yaml'
        ]),
        description='Path to detector parameters YAML file'
    )
    
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='stag_detector',
        description='Namespace for the detector node'
    )
    
    # Detector node
    detector_node = Node(
        package='stag_ros2_enhanced',
        executable='detector_node',
        name='stag_detector',
        namespace=LaunchConfiguration('namespace'),
        parameters=[LaunchConfiguration('config_file'),
                     {'use_sim_time': True}],
        output='screen',
        emulate_tty=True,
    )
    
    return LaunchDescription([
        config_file_arg,
        namespace_arg,
        detector_node,
    ])
