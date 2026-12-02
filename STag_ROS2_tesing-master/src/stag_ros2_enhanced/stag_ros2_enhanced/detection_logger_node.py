#!/usr/bin/env python3
"""
Detection Logger Node

Logs STag marker detections to a JSONL file for post-processing analysis.
Records timestamp, frame_id, and detected marker IDs for each detection tick.
"""

import json
import os
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray


class DetectionLoggerNode(Node):
    """
    ROS2 node that logs marker detections to a JSONL file.
    
    Subscribes to MarkerArray topic and writes detection data in JSON Lines format:
    {"timestamp": 1729692345.123456, "frame_id": 0, "marker_ids": [0, 5, 12]}
    """
    
    def __init__(self):
        super().__init__('detection_logger')
        
        # Declare parameters
        self._declare_parameters()
        
        # Load parameters
        self._load_parameters()
        
        # Initialize logging
        self.frame_count = 0
        self.log_file_handle = None
        self._setup_log_file()
        
        # Subscribe to markers topic
        self.markers_sub = self.create_subscription(
            MarkerArray,
            self.markers_topic,
            self.markers_callback,
            10
        )
        
        self.get_logger().info('Detection Logger initialized')
        self.get_logger().info(f'  Logging to: {self.log_file_path}')
        self.get_logger().info(f'  Markers topic: {self.markers_topic}')
        self.get_logger().info(f'  Include metadata: {self.include_metadata}')
    
    def _declare_parameters(self):
        """Declare all ROS2 parameters"""
        # Log file path (absolute or relative to current working directory)
        self.declare_parameter('log_file_path', 'detections.jsonl')
        
        # Markers topic to subscribe to
        self.declare_parameter('markers_topic', '/stag_detector/markers')
        
        # Include additional metadata in logs
        self.declare_parameter('include_metadata', False)
        
        # Auto-create directories if they don't exist
        self.declare_parameter('auto_create_dirs', True)
    
    def _load_parameters(self):
        """Load all parameters from ROS2 parameter server"""
        self.log_file_path = self.get_parameter('log_file_path').value
        self.markers_topic = self.get_parameter('markers_topic').value
        self.include_metadata = self.get_parameter('include_metadata').value
        self.auto_create_dirs = self.get_parameter('auto_create_dirs').value
    
    def _setup_log_file(self):
        """Setup log file for writing"""
        try:
            # Expand user path if needed
            log_path = Path(self.log_file_path).expanduser()
            
            # Create directories if needed
            if self.auto_create_dirs:
                log_path.parent.mkdir(parents=True, exist_ok=True)
            
            # Open file for appending (or create new)
            self.log_file_handle = open(log_path, 'a', buffering=1)  # Line buffering
            
            # Write header comment (JSONL supports comments with //)
            if log_path.stat().st_size == 0:  # New file
                header = {
                    "log_type": "stag_detection_log",
                    "version": "1.0",
                    "created_at": datetime.now().isoformat(),
                    "format": "Each line is a JSON object with timestamp, frame_id, and marker_ids"
                }
                self.log_file_handle.write(f"// {json.dumps(header)}\n")
            
            self.get_logger().info(f'Log file opened: {log_path}')
            
        except Exception as e:
            self.get_logger().error(f'Failed to open log file: {e}')
            raise
    
    def markers_callback(self, msg):
        """
        Process incoming MarkerArray and log detection data.
        
        Extracts marker IDs from the MarkerArray (filters out text markers)
        and writes to JSONL file.
        """
        # Extract marker IDs (filter out text markers which have ID offset)
        marker_ids = []
        for marker in msg.markers:
            # Text markers have namespace "stag_marker_ids" and ID offset
            if marker.ns == "stag_markers":
                marker_ids.append(marker.id)
        
        # Sort for consistency
        marker_ids.sort()
        
        # Get current timestamp
        timestamp = self.get_clock().now().to_msg()
        timestamp_sec = timestamp.sec + timestamp.nanosec * 1e-9
        
        # Create log entry
        log_entry = {
            "timestamp": timestamp_sec,
            "frame_id": self.frame_count,
            "marker_ids": marker_ids
        }
        
        # Add metadata if enabled
        if self.include_metadata:
            log_entry["num_markers"] = len(marker_ids)
            log_entry["total_msg_markers"] = len(msg.markers)
        
        # Write to file
        try:
            self.log_file_handle.write(json.dumps(log_entry) + '\n')
            self.frame_count += 1
            
            # Periodic logging
            if self.frame_count % 100 == 0:
                self.get_logger().info(
                    f'Logged {self.frame_count} frames, last detection: {len(marker_ids)} markers',
                    throttle_duration_sec=5.0
                )
        
        except Exception as e:
            self.get_logger().error(f'Failed to write to log file: {e}')
    
    def destroy_node(self):
        """Cleanup: close log file"""
        if self.log_file_handle:
            try:
                # Write footer
                footer = {
                    "log_type": "stag_detection_log_end",
                    "total_frames": self.frame_count,
                    "closed_at": datetime.now().isoformat()
                }
                self.log_file_handle.write(f"// {json.dumps(footer)}\n")
                
                self.log_file_handle.close()
                self.get_logger().info(f'Log file closed. Total frames logged: {self.frame_count}')
            except Exception as e:
                self.get_logger().error(f'Error closing log file: {e}')
        
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DetectionLoggerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
