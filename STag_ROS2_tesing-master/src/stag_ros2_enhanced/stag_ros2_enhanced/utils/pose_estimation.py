"""
Pose Estimation and TF Utilities

Helper functions for estimating marker poses and broadcasting TF transforms.
"""

import numpy as np
import cv2
from geometry_msgs.msg import TransformStamped, Quaternion
from scipy.spatial.transform import Rotation as R


def estimate_marker_pose(corners, marker_size, camera_matrix, dist_coeffs):
    """
    Estimate 6DOF pose of a marker using solvePnP.
    
    Args:
        corners: Marker corner points (4x2 array)
        marker_size: Physical size of marker in meters
        camera_matrix: Camera intrinsic matrix (3x3)
        dist_coeffs: Distortion coefficients
        
    Returns:
        tuple: (translation_vector, rotation_vector) or (None, None) if failed
    """
    # Define 3D object points for marker corners
    # Corners are ordered: top-left, top-right, bottom-right, bottom-left
    half_size = marker_size / 2.0
    object_points = np.array([
        [-half_size,  half_size, 0],  # Top-left
        [ half_size,  half_size, 0],  # Top-right
        [ half_size, -half_size, 0],  # Bottom-right
        [-half_size, -half_size, 0]   # Bottom-left
    ], dtype=np.float32)
    
    # Get image points
    if len(corners.shape) == 3:
        image_points = corners[0].astype(np.float32)
    else:
        image_points = corners.astype(np.float32)
    
    # Solve PnP
    success, rvec, tvec = cv2.solvePnP(
        object_points,
        image_points,
        camera_matrix,
        dist_coeffs,
        flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    
    if success:
        return tvec, rvec
    else:
        return None, None


def rotation_vector_to_quaternion(rvec):
    """
    Convert rotation vector to quaternion.
    
    Args:
        rvec: Rotation vector from cv2.solvePnP
        
    Returns:
        Quaternion message (x, y, z, w)
    """
    # Convert rotation vector to rotation matrix
    rotation_matrix, _ = cv2.Rodrigues(rvec)
    
    # Convert rotation matrix to quaternion using scipy
    r = R.from_matrix(rotation_matrix)
    quat = r.as_quat()  # Returns [x, y, z, w]
    
    q = Quaternion()
    q.x = float(quat[0])
    q.y = float(quat[1])
    q.z = float(quat[2])
    q.w = float(quat[3])
    
    return q


def create_transform_stamped(translation, rotation, marker_id, camera_frame, marker_frame_prefix, timestamp):
    """
    Create a TransformStamped message for TF broadcasting.
    
    Args:
        translation: Translation vector (3x1 numpy array)
        rotation: Rotation vector (3x1 numpy array)
        marker_id: Marker ID number
        camera_frame: Parent frame (camera)
        marker_frame_prefix: Prefix for marker frames
        timestamp: ROS timestamp
        
    Returns:
        TransformStamped message
    """
    transform = TransformStamped()
    
    # Set header
    transform.header.stamp = timestamp
    transform.header.frame_id = camera_frame
    transform.child_frame_id = f"{marker_frame_prefix}{marker_id}"
    
    # Set translation (handle both 1D and 2D arrays)
    if len(translation.shape) == 2:
        # Shape is (3, 1)
        transform.transform.translation.x = float(translation[0][0])
        transform.transform.translation.y = float(translation[1][0])
        transform.transform.translation.z = float(translation[2][0])
    else:
        # Shape is (3,)
        transform.transform.translation.x = float(translation[0])
        transform.transform.translation.y = float(translation[1])
        transform.transform.translation.z = float(translation[2])
    
    # Convert rotation vector to quaternion
    transform.transform.rotation = rotation_vector_to_quaternion(rotation)
    
    return transform


def parse_camera_info(camera_info_msg):
    """
    Parse camera calibration parameters from CameraInfo message.
    
    Args:
        camera_info_msg: sensor_msgs/CameraInfo message
        
    Returns:
        tuple: (camera_matrix, dist_coeffs)
    """
    # Extract camera matrix
    K = np.array(camera_info_msg.k).reshape(3, 3)
    
    # Extract distortion coefficients
    D = np.array(camera_info_msg.d)
    
    return K, D
