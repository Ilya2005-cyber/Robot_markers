"""
Launch file for STag marker detector with logging and rosbag recording

This launch file starts:
1. STag detector node
2. Detection logger node (writes JSONL log)
3. rosbag2 record (records image topics)

All paths are configurable via launch arguments for easy orchestration.
"""

import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for STag detector with logging"""
    
    # Get package directory (share directory)
    pkg_share = (FindPackageShare('stag_ros2_enhanced'))
    output_path = "/home/app/ros2_ws/src/logging_files"
    
    # ===== Launch Arguments =====
    
    # Detector configuration
    detector_config_arg = DeclareLaunchArgument(
        'detector_config',
        default_value=PathJoinSubstitution([
            pkg_share,
            'config',
            'detector_params.yaml'
        ]),
        description='Path to detector parameters YAML file'
    )
    
    # Marker type override (optional, overrides value in YAML if provided)
    marker_type_arg = DeclareLaunchArgument(
        'marker_type',
        default_value='',
        description='Marker type to detect (HD17, HC21, HG17, etc.). Overrides YAML config if set.'
    )
    
    # Namespace
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='stag_detector',
        description='Namespace for the detector and logger nodes'
    )
    
    # Logging configuration
    enable_logging_arg = DeclareLaunchArgument(
        'enable_logging',
        default_value='true',
        description='Enable detection logging to JSONL file'
    )
    
    log_file_path_arg = DeclareLaunchArgument(
        'log_file_path',
        default_value=PathJoinSubstitution([output_path, 'output', 'logs', 'detections.jsonl']),
        description='Path to detection log file (JSONL format)'
    )
    
    log_include_metadata_arg = DeclareLaunchArgument(
        'log_include_metadata',
        default_value='false',
        description='Include additional metadata in log entries'
    )
    
    # Rosbag configuration
    enable_rosbag_arg = DeclareLaunchArgument(
        'enable_rosbag',
        default_value='true',
        description='Enable rosbag recording of image topics'
    )
    
    rosbag_output_dir_arg = DeclareLaunchArgument(
        'rosbag_output_dir',
        default_value=PathJoinSubstitution([output_path, 'output', 'bags']),
        description='Directory for rosbag output'
    )
    
    rosbag_name_arg = DeclareLaunchArgument(
        'rosbag_name',
        default_value='stag_recording',
        description='Name for rosbag file (timestamp will be appended)'
    )
    
    # Topics to record (space-separated)
    rosbag_topics_arg = DeclareLaunchArgument(
        'rosbag_topics',
        default_value='/camera/camera/color/image_raw',
        description='Topics to record in rosbag (space-separated)'
    )
    
    # ===== Nodes =====
    
    # STag Detector Node
    # Note: Parameters are merged in order - YAML first, then explicit overrides
    # If marker_type argument is provided (not empty), it overrides the YAML value
    detector_node = Node(
        package='stag_ros2_enhanced',
        executable='detector_node',
        name='stag_detector',
        namespace=LaunchConfiguration('namespace'),
        parameters=[
            LaunchConfiguration('detector_config'),
            {
                'marker_type': LaunchConfiguration('marker_type')
            }
        ],
        output='screen',
        emulate_tty=True,
    )
    
    # Detection Logger Node
    logger_node = Node(
        package='stag_ros2_enhanced',
        executable='detection_logger_node',
        name='detection_logger',
        namespace=LaunchConfiguration('namespace'),
        parameters=[{
            'log_file_path': LaunchConfiguration('log_file_path'),
            'markers_topic': [LaunchConfiguration('namespace'), '/markers'],
            'include_metadata': LaunchConfiguration('log_include_metadata'),
            'auto_create_dirs': True
        }],
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('enable_logging'))
    )
    
    # Rosbag Record Process
    # Note: Using ExecuteProcess instead of Node since ros2 bag is a CLI tool
    # Topics are passed as space-separated string and need to be split
    rosbag_record = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', [LaunchConfiguration('rosbag_output_dir'), '/', LaunchConfiguration('rosbag_name')],
            '-s', 'sqlite3', LaunchConfiguration('rosbag_topics')
        ],
        output='screen',
        shell=True,  # Shell=True allows proper parsing of space-separated topics
        condition=IfCondition(LaunchConfiguration('enable_rosbag'))
    )
    
    # Log informational messages
    log_info_start = LogInfo(
        msg=[
            'Starting STag Detector with Logging\n',
            '  Namespace: ', LaunchConfiguration('namespace'), '\n',
            '  Logging enabled: ', LaunchConfiguration('enable_logging'), '\n',
            '  Log file: ', LaunchConfiguration('log_file_path'), '\n',
            '  Rosbag enabled: ', LaunchConfiguration('enable_rosbag'), '\n',
            '  Rosbag output: ', LaunchConfiguration('rosbag_output_dir'), '/', 
            LaunchConfiguration('rosbag_name')
        ]
    )
    
    # ===== Launch Description =====
    
    return LaunchDescription([
        # Arguments
        detector_config_arg,
        marker_type_arg,
        namespace_arg,
        enable_logging_arg,
        log_file_path_arg,
        log_include_metadata_arg,
        enable_rosbag_arg,
        rosbag_output_dir_arg,
        rosbag_name_arg,
        rosbag_topics_arg,
        
        # Info
        log_info_start,
        
        # Nodes and processes
        detector_node,
        logger_node,
        rosbag_record,
    ])
