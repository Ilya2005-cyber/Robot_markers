#!/usr/bin/env python3
"""
STag Marker Detector Node

Main ROS2 node for detecting STag markers in image streams.
Supports HD, HG, HC, and HO marker types with optional visualization
and TF broadcasting.
"""

import time
from collections import defaultdict

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import cv2

from sensor_msgs.msg import Image, CameraInfo
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header, ColorRGBA
from geometry_msgs.msg import Point
from cv_bridge import CvBridge, CvBridgeError
from tf2_ros import TransformBroadcaster

from stag_ros2_enhanced.utils.pose_estimation import (
    estimate_marker_pose,
    rotation_vector_to_quaternion,
    create_transform_stamped
)

from stag_ros2_enhanced.utils.detection_strategies import (
    STagDetector,
    draw_detections,
    filter_duplicate_detections
)


class STagDetectorNode(Node):
    """ROS2 node for STag marker detection"""
    
    def __init__(self):
        super().__init__('stag_detector')
        
        # Declare parameters
        self._declare_parameters()
        
        # Get parameters
        self._load_parameters()
        
        # Initialize components
        self.bridge = CvBridge()
        self.detector = STagDetector(self.marker_type, self.error_correction)
        
        # Camera calibration (from camera_info topic)
        self.camera_matrix = None
        self.dist_coeffs = None
        self.camera_info_received = False
        
        # Detection tracking for stability
        self.detection_history = defaultdict(list)
        self.last_detection_time = defaultdict(float)
        
        # Statistics
        self.detection_times = []
        self.frame_count = 0
        self.last_stats_time = time.time()
        
        # TF broadcaster
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.get_logger().info('TF broadcasting enabled')
        
        # Set up QoS profiles
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscribers
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            qos_profile
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            10
        )
        
        # Publishers
        if self.show_detection:
            self.detection_image_pub = self.create_publisher(
                Image,
                self.detection_image_topic,
                10
            )
        
        self.markers_pub = self.create_publisher(
            MarkerArray,
            '~/markers',
            10
        )
        
        self.stats_pub = self.create_publisher(
            MarkerArray,  # Using MarkerArray to publish text statistics
            '~/statistics',
            10
        )
        
        self.get_logger().info(f'STag Detector initialized')
        self.get_logger().info(f'  Marker type: {self.marker_type}')
        self.get_logger().info(f'  Image topic: {self.image_topic}')
        self.get_logger().info(f'  Show detection: {self.show_detection}')
        if self.publish_tf:
            if self.marker_size > 0:
                self.get_logger().info(f'  Publish TF: {self.publish_tf} (marker size: {self.marker_size}m)')
            else:
                self.get_logger().warn('  Publish TF: enabled but marker_size=0 (TF will not work!)')
        else:
            self.get_logger().info(f'  Publish TF: {self.publish_tf}')
        self.get_logger().info(f'  Marker tracking: {self.enable_marker_tracking}')
    
    def _declare_parameters(self):
        """Declare all ROS2 parameters"""
        # Image topics
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        
        # Detection parameters
        self.declare_parameter('marker_type', 'HD17')
        self.declare_parameter('error_correction', -1)
        
        # Marker physical properties (required only for TF broadcasting)
        self.declare_parameter('marker_size', 0.0)  # meters, 0 = not specified
        
        # Visualization
        self.declare_parameter('show_detection', False)
        self.declare_parameter('detection_image_topic', '~/detection_image')
        self.declare_parameter('show_rejected', True)
        
        # TF broadcasting (TODO: implement)
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('marker_frame_prefix', 'stag_marker_')
        
        # Marker tracking
        self.declare_parameter('enable_marker_tracking', True)
        self.declare_parameter('tracking_distance_threshold', 10.0)
        self.declare_parameter('tracking_timeout', 0.5)  # seconds
        
        # Statistics
        self.declare_parameter('publish_statistics', True)
        self.declare_parameter('statistics_update_rate', 1.0)  # Hz
    
    def _load_parameters(self):
        """Load all parameters from ROS2 parameter server"""
        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        
        self.marker_type = self.get_parameter('marker_type').value
        self.error_correction = self.get_parameter('error_correction').value
        
        self.marker_size = self.get_parameter('marker_size').value
        
        self.show_detection = self.get_parameter('show_detection').value
        self.detection_image_topic = self.get_parameter('detection_image_topic').value
        self.show_rejected = self.get_parameter('show_rejected').value
        
        self.publish_tf = self.get_parameter('publish_tf').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.marker_frame_prefix = self.get_parameter('marker_frame_prefix').value
        
        self.enable_marker_tracking = self.get_parameter('enable_marker_tracking').value
        self.tracking_distance_threshold = self.get_parameter('tracking_distance_threshold').value
        self.tracking_timeout = self.get_parameter('tracking_timeout').value
        
        self.publish_statistics = self.get_parameter('publish_statistics').value
        self.statistics_update_rate = self.get_parameter('statistics_update_rate').value
    
    def camera_info_callback(self, msg):
        """Process camera calibration info"""
        if not self.camera_info_received:
            # Parse camera matrix and distortion coefficients
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)
            self.camera_info_received = True
            self.get_logger().info('Camera calibration received')
    
    def image_callback(self, msg):
        """Process incoming image and detect markers"""
        start_time = time.time()
        
        try:
            # Convert ROS Image to OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge error: {e}')
            return
        
        # Detect markers
        detection_start = time.time()
        corners, ids, rejected = self.detector.detect(cv_image)
        detection_time = time.time() - detection_start
        
        # Track detections for stability
        if self.enable_marker_tracking and len(corners) > 0:
            corners, ids = self._track_markers(corners, ids)
        
        # Publish visualization markers for RViz
        self._publish_rviz_markers(corners, ids, msg.header)
        
        # Publish detection image if enabled
        if self.show_detection:
            self._publish_detection_image(cv_image, corners, ids, rejected, msg.header)
        
        # Publish TF transforms if enabled
        if self.publish_tf and self.camera_info_received and len(corners) > 0 and self.marker_size > 0:
            self._publish_tf_transforms(corners, ids, msg.header)
        
        # Update statistics
        total_time = time.time() - start_time
        self._update_statistics(detection_time, total_time, len(corners) if ids is not None else 0)
        
        # Publish statistics periodically
        if self.publish_statistics:
            self._publish_statistics()
    
    def _track_markers(self, corners, ids):
        """
        Track markers for stable detections.
        Filters out duplicate detections based on spatial proximity.
        """
        current_time = time.time()
        
        # Remove old detections from history
        for marker_id in list(self.detection_history.keys()):
            if current_time - self.last_detection_time[marker_id] > self.tracking_timeout:
                del self.detection_history[marker_id]
                del self.last_detection_time[marker_id]
        
        # Filter duplicates based on distance
        if len(corners) > 1:
            corners, ids = filter_duplicate_detections(
                corners,
                ids,
                self.tracking_distance_threshold
            )
        
        # Update detection history
        if ids is not None:
            for i, marker_id in enumerate(ids):
                marker_id = int(marker_id[0])
                self.last_detection_time[marker_id] = current_time
        
        return corners, ids
    
    def _publish_rviz_markers(self, corners, ids, header):
        """Publish visualization markers for RViz"""
        marker_array = MarkerArray()
        
        if ids is None or len(ids) == 0:
            # Publish empty array to clear old markers
            self.markers_pub.publish(marker_array)
            return
        
        for i, corner in enumerate(corners):
            if i >= len(ids):
                break
            
            marker_id = int(ids[i][0])
            
            # Create marker for visualization
            marker = Marker()
            marker.header = header
            marker.ns = "stag_markers"
            marker.id = marker_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            
            # Set marker pose (at image plane, Z=0)
            marker.pose.orientation.w = 1.0
            
            # Set scale
            marker.scale.x = 2.0  # Line width
            
            # Set color (green)
            marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            
            # Add corner points
            corner_points = corner[0]
            for point in corner_points:
                p = Point()
                p.x = float(point[0])
                p.y = float(point[1])
                p.z = 0.0
                marker.points.append(p)
            
            # Close the loop
            p = Point()
            p.x = float(corner_points[0][0])
            p.y = float(corner_points[0][1])
            p.z = 0.0
            marker.points.append(p)
            
            marker_array.markers.append(marker)
            
            # Add text marker for ID
            text_marker = Marker()
            text_marker.header = header
            text_marker.ns = "stag_marker_ids"
            text_marker.id = marker_id + 10000  # Offset to avoid ID collision
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            
            # Position at marker center
            center = corner_points.mean(axis=0)
            text_marker.pose.position.x = float(center[0])
            text_marker.pose.position.y = float(center[1])
            text_marker.pose.position.z = 0.0
            text_marker.pose.orientation.w = 1.0
            
            # Set text properties
            text_marker.scale.z = 20.0  # Text size
            text_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text_marker.text = f"ID:{marker_id}"
            if self.marker_size > 0:
                text_marker.text += f"\n{self.marker_size*1000:.0f}mm"
            
            marker_array.markers.append(text_marker)
        
        self.markers_pub.publish(marker_array)
    
    def _publish_detection_image(self, image, corners, ids, rejected, header):
        """Publish image with drawn detections"""
        # Draw detections on image
        detection_image = draw_detections(
            image,
            corners,
            ids,
            rejected if self.show_rejected else None,
            self.show_rejected,
            marker_type=self.marker_type  # Add marker type to visualization
        )
        
        # Add statistics overlay
        h, w = detection_image.shape[:2]
        num_detected = len(ids) if ids is not None else 0
        num_rejected = len(rejected) if rejected is not None else 0
        
        # Draw semi-transparent background for stats in bottom-left
        overlay = detection_image.copy()
        cv2.rectangle(
            overlay,
            (5, h - 100),
            (350, h - 5),
            (0, 0, 0),
            -1
        )
        cv2.addWeighted(overlay, 0.6, detection_image, 0.4, 0, detection_image)
        
        # Add detection count text (bottom-left)
        cv2.putText(
            detection_image,
            f"Detected: {num_detected} | Rejected: {num_rejected}",
            (10, h - 70),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )
        
        # Add FPS text (bottom-left)
        if len(self.detection_times) > 0:
            avg_time = sum(self.detection_times[-30:]) / min(len(self.detection_times), 30)
            fps = 1.0 / avg_time if avg_time > 0 else 0
            cv2.putText(
                detection_image,
                f"FPS: {fps:.1f}",
                (10, h - 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2
            )
        
        # Add Marker Type text (bottom-left)
        cv2.putText(
            detection_image,
            f"Marker Type: {self.marker_type}",
            (10, h - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2
        )
        
        # Convert back to ROS Image and publish
        try:
            detection_msg = self.bridge.cv2_to_imgmsg(detection_image, encoding='bgr8')
            detection_msg.header = header
            self.detection_image_pub.publish(detection_msg)
        except CvBridgeError as e:
            self.get_logger().error(f'CV Bridge error: {e}')
    
    def _publish_tf_transforms(self, corners, ids, header):
        """
        Publish TF transforms for detected markers.
        
        Uses cv2.solvePnP to estimate 6DOF pose of each marker
        and broadcasts as TF transform.
        """
        if ids is None or len(corners) == 0:
            return
        
        for i, marker_id in enumerate(ids):
            marker_id_int = int(marker_id[0])
            
            # Estimate marker pose using solvePnP
            tvec, rvec = estimate_marker_pose(
                corners[i],
                self.marker_size,
                self.camera_matrix,
                self.dist_coeffs
            )
            
            if tvec is None or rvec is None:
                self.get_logger().debug(f'Failed to estimate pose for marker {marker_id_int}')
                continue
            
            # Create transform message
            transform = create_transform_stamped(
                tvec,
                rvec,
                marker_id_int,
                self.camera_frame,
                self.marker_frame_prefix,
                header.stamp
            )
            
            # Broadcast transform
            self.tf_broadcaster.sendTransform(transform)
            
            self.get_logger().debug(
                f'Published TF for marker {marker_id_int}: '
                f'pos=[{tvec[0][0]:.3f}, {tvec[1][0]:.3f}, {tvec[2][0]:.3f}]'
            )
    
    def _update_statistics(self, detection_time, total_time, num_detected):
        """Update detection statistics"""
        self.detection_times.append(total_time)
        if len(self.detection_times) > 100:
            self.detection_times.pop(0)
        self.frame_count += 1
    
    def _publish_statistics(self):
        """Publish detection statistics"""
        current_time = time.time()
        
        # Publish at specified rate
        if current_time - self.last_stats_time < 1.0 / self.statistics_update_rate:
            return
        
        self.last_stats_time = current_time
        
        # Calculate statistics
        if len(self.detection_times) == 0:
            return
        
        avg_time = sum(self.detection_times) / len(self.detection_times)
        fps = 1.0 / avg_time if avg_time > 0 else 0
        
        # Log statistics
        self.get_logger().info(
            f'Stats: FPS={fps:.1f}, Avg time={avg_time*1000:.1f}ms, Frames={self.frame_count}',
            throttle_duration_sec=5.0
        )


def main(args=None):
    rclpy.init(args=args)
    node = STagDetectorNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
