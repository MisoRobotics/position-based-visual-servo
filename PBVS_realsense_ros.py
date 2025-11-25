#!/usr/bin/env python3
# pip install --upgrade opencv-python
# pip3 install pyrealsense2
"""
Position-Based Visual Servo with RealSense depth camera and ROS publishing
This script extends PBVS_realsense.py to publish marker pose data to ROS topics
"""

import argparse
import numpy as np
import cv2
import math
import time
import matplotlib.pyplot as plt

# Computer vision imports
from cv2 import aruco
import aruco_axis
import GUI
import rotm2euler

# ROS imports
import rospy
from geometry_msgs.msg import Pose, PoseStamped, Transform, TransformStamped
from fiducial_msgs.msg import FiducialTransform, FiducialTransformArray
from std_msgs.msg import Header

# RealSense imports
try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False
    print("Warning: pyrealsense2 not available. RealSense features disabled.")

# Parse arguments
parser = argparse.ArgumentParser(description='Position-Based Visual Servo with RealSense and ROS')
parser.add_argument('--use_realsense', action='store_true', help='Use RealSense depth camera')
parser.add_argument('--depth_only', action='store_true', help='Use depth-only positioning (no solvePnP)')
parser.add_argument('--show_gui', action='store_true', help='Show GUI information overlay')
parser.add_argument('--show_charts', action='store_true', help='Show real-time pose charts')
parser.add_argument('--topic_name', default='/aruco_pose', help='ROS topic name for pose publishing')
parser.add_argument('--frame_id', default='camera_frame', help='Frame ID for published poses')
parser.add_argument('--marker_size', type=float, default=21.5, help='ArUco marker size in mm')
parser.add_argument('--publish_rate', type=float, default=30.0, help='ROS publishing rate in Hz')
parser.add_argument('--max_markers', type=int, default=2, help='Maximum number of markers to detect simultaneously')
parser.add_argument('--blacklist_regions', type=str, default='', 
                   help='Blacklist regions to mask out (format: "x1,y1,x2,y2;x1,y1,x2,y2" for multiple rectangles)')

args = parser.parse_args()

# Parse blacklist regions
blacklist_regions = []
if args.blacklist_regions:
    try:
        for region_str in args.blacklist_regions.split(';'):
            if region_str.strip():
                coords = [int(x.strip()) for x in region_str.split(',')]
                if len(coords) == 4:
                    blacklist_regions.append(tuple(coords))
                    print(f"[INFO]: Blacklist region added: ({coords[0]}, {coords[1]}) to ({coords[2]}, {coords[3]})")
    except Exception as e:
        print(f"[ERROR]: Failed to parse blacklist regions: {e}")

# Constants
MARKER_SIZE = args.marker_size
RED = (0, 0, 255)
GREEN = (0, 255, 0)
BLUE = (255, 0, 0)

class RealSenseCamera:
    """RealSense camera interface with enhanced timeout handling"""
    
    def __init__(self, width=640, height=480, fps=15):
        if not REALSENSE_AVAILABLE:
            raise ImportError("pyrealsense2 not available")
        
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Configure streams with lower frame rate for stability
        self.config.enable_stream(
            rs.stream.color, width, height, rs.format.bgr8, fps
        )
        self.config.enable_stream(
            rs.stream.depth, width, height, rs.format.z16, fps
        )
        
        # Start streaming with longer timeout
        profile = self.pipeline.start(self.config)
        
        # Get depth scale
        depth_sensor = profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()
        
        # Get intrinsics
        color_stream = profile.get_stream(rs.stream.color)
        self.color_intrinsics = (
            color_stream.as_video_stream_profile().get_intrinsics()
        )
        
        # Create align object to align depth to color
        self.align = rs.align(rs.stream.color)
        
        print(f"[INFO]: RealSense camera initialized - Depth scale: {self.depth_scale}")
        print(f"[INFO]: Color intrinsics: fx={self.color_intrinsics.fx:.2f}, fy={self.color_intrinsics.fy:.2f}")
        
    def get_frames(self, timeout_ms=5000):
        """Get aligned color and depth frames"""
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms)
            aligned_frames = self.align.process(frames)
            
            depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()
            
            if not depth_frame or not color_frame:
                return None, None
                
            # Convert images to numpy arrays
            depth_image = np.asanyarray(depth_frame.get_data())
            color_image = np.asanyarray(color_frame.get_data())
            
            return color_image, depth_image
            
        except Exception as e:
            print(f"[ERROR]: Failed to get frames: {e}")
            return None, None
    
    def get_3d_point(self, pixel_x, pixel_y, depth_image):
        """Convert pixel coordinates and depth to 3D point"""
        if pixel_y >= depth_image.shape[0] or pixel_x >= depth_image.shape[1]:
            return None
            
        depth_value = depth_image[pixel_y, pixel_x]
        if depth_value == 0:
            return None
            
        # Convert pixel to 3D point using camera intrinsics
        point_3d = rs.rs2_deproject_pixel_to_point(
            self.color_intrinsics,
            [pixel_x, pixel_y],
            depth_value * self.depth_scale
        )
        
        return np.array(point_3d)
    
    def get_camera_matrix(self):
        """Get camera intrinsic matrix in OpenCV format"""
        fx = self.color_intrinsics.fx
        fy = self.color_intrinsics.fy
        cx = self.color_intrinsics.ppx  
        cy = self.color_intrinsics.ppy
        
        K = np.array([[fx, 0, cx],
                      [0, fy, cy], 
                      [0, 0, 1]], dtype=np.float32)
        
        # Distortion coefficients
        dist = np.array([self.color_intrinsics.coeffs], dtype=np.float32)
        
        return K, dist
    
    def release(self):
        """Stop the pipeline"""
        self.pipeline.stop()

class ArUcoPosePublisher:
    """ROS publisher for ArUco marker poses"""
    
    def __init__(self, topic_name, frame_id):
        self.frame_id = frame_id
        
        # Initialize ROS publishers
        self.pose_pub = rospy.Publisher(topic_name, PoseStamped, queue_size=10)
        self.transform_pub = rospy.Publisher(
            topic_name + '_transform', TransformStamped, queue_size=10
        )
        self.fiducial_pub = rospy.Publisher(
            '/fiducial_transforms', FiducialTransformArray, queue_size=10
        )
        
        rospy.loginfo(f"ArUco pose publisher initialized - topic: {topic_name}, frame: {frame_id}")
    
    def publish_pose(
        self,
        tvec,
        rvec,
        marker_id=0,
        image_error=0.0,
        object_error=0.0,
        marker_area=0.0
    ):
        """Publish single marker pose in multiple ROS message formats"""
        
        # Create timestamp
        stamp = rospy.Time.now()
        
        # Convert rotation vector to quaternion
        R, _ = cv2.Rodrigues(rvec)
        from tf.transformations import quaternion_from_matrix
        
        # Create 4x4 transformation matrix
        T = np.eye(4)
        T[:3, :3] = R
        quat = quaternion_from_matrix(T)
        
        # 1. Publish PoseStamped (only for the first marker for backward compatibility)
        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = stamp
        pose_stamped.header.frame_id = self.frame_id
        pose_stamped.pose.position.x = tvec[0] / 1000.0  # Convert mm to m
        pose_stamped.pose.position.y = tvec[1] / 1000.0
        pose_stamped.pose.position.z = tvec[2] / 1000.0
        pose_stamped.pose.orientation.x = quat[0]
        pose_stamped.pose.orientation.y = quat[1]
        pose_stamped.pose.orientation.z = quat[2]
        pose_stamped.pose.orientation.w = quat[3]
        self.pose_pub.publish(pose_stamped)
        
        # 2. Publish TransformStamped
        transform_stamped = TransformStamped()
        transform_stamped.header.stamp = stamp
        transform_stamped.header.frame_id = self.frame_id
        transform_stamped.child_frame_id = f"aruco_marker_{marker_id}"
        transform_stamped.transform.translation.x = tvec[0] / 1000.0
        transform_stamped.transform.translation.y = tvec[1] / 1000.0
        transform_stamped.transform.translation.z = tvec[2] / 1000.0
        transform_stamped.transform.rotation.x = quat[0]
        transform_stamped.transform.rotation.y = quat[1]
        transform_stamped.transform.rotation.z = quat[2]
        transform_stamped.transform.rotation.w = quat[3]
        self.transform_pub.publish(transform_stamped)
        
    def publish_multiple_poses(self, marker_data_list):
        """Publish multiple marker poses in FiducialTransformArray format
        
        Args:
            marker_data_list: List of dictionaries containing marker data:
                {'tvec': translation_vector, 'rvec': rotation_vector, 'marker_id': int,
                 'image_error': float, 'object_error': float, 'marker_area': float}
        """
        if not marker_data_list:
            return
            
        # Create timestamp
        stamp = rospy.Time.now()
        
        # Create FiducialTransformArray for all markers
        fiducial_array = FiducialTransformArray()
        fiducial_array.header.stamp = stamp
        fiducial_array.header.frame_id = self.frame_id
        fiducial_array.image_seq = 0  # Could be incremented if needed
        
        from tf.transformations import quaternion_from_matrix
        
        for marker_data in marker_data_list:
            tvec = marker_data['tvec']
            rvec = marker_data['rvec']
            marker_id = marker_data['marker_id']
            image_error = marker_data.get('image_error', 0.0)
            object_error = marker_data.get('object_error', 0.0)
            marker_area = marker_data.get('marker_area', 0.0)
            
            # Convert rotation vector to quaternion
            R, _ = cv2.Rodrigues(rvec)
            T = np.eye(4)
            T[:3, :3] = R
            quat = quaternion_from_matrix(T)
            
            # Create fiducial transform
            fiducial_transform = FiducialTransform()
            fiducial_transform.fiducial_id = marker_id
            fiducial_transform.transform.translation.x = tvec[0] / 1000.0
            fiducial_transform.transform.translation.y = tvec[1] / 1000.0
            fiducial_transform.transform.translation.z = tvec[2] / 1000.0
            fiducial_transform.transform.rotation.x = quat[0]
            fiducial_transform.transform.rotation.y = quat[1]
            fiducial_transform.transform.rotation.z = quat[2]
            fiducial_transform.transform.rotation.w = quat[3]
            fiducial_transform.image_error = image_error
            fiducial_transform.object_error = object_error
            fiducial_transform.fiducial_area = marker_area
            fiducial_transform.marker_ids = [marker_id]
            
            fiducial_array.transforms.append(fiducial_transform)
        
        self.fiducial_pub.publish(fiducial_array)

def apply_blacklist_mask(frame, blacklist_regions):
    """Apply blacklist mask to frame by setting regions to black
    
    Args:
        frame: Input image
        blacklist_regions: List of (x1, y1, x2, y2) tuples defining rectangles to mask
        
    Returns:
        Masked frame
    """
    if not blacklist_regions:
        return frame
    
    masked_frame = frame.copy()
    for x1, y1, x2, y2 in blacklist_regions:
        # Ensure coordinates are within frame bounds
        h, w = masked_frame.shape[:2]
        x1 = max(0, min(x1, w))
        x2 = max(0, min(x2, w))
        y1 = max(0, min(y1, h))
        y2 = max(0, min(y2, h))
        
        # Set region to black (0)
        if len(masked_frame.shape) == 3:  # Color image
            masked_frame[y1:y2, x1:x2] = [0, 0, 0]
        else:  # Grayscale
            masked_frame[y1:y2, x1:x2] = 0
            
    return masked_frame

def get_marker_3d_position_from_depth(corners, depth_image, rs_camera):
    """Get 3D position of marker center using depth information"""
    # Calculate marker center from corners
    corner_points = corners[0][0]
    center_x = int(np.mean(corner_points[:, 0]))
    center_y = int(np.mean(corner_points[:, 1]))
    
    # Get 3D position from depth
    point_3d = rs_camera.get_3d_point(center_x, center_y, depth_image)
    
    if point_3d is not None:
        # Convert from RealSense coordinate system (x=right, y=down, z=forward)
        # to camera coordinate system (x=right, y=up, z=backward) 
        x, y, z = point_3d
        return np.array([x, -y, -z])  # Flip Y and Z to match camera coordinates
    
    return None

def enhance_pose_with_depth(
    rvec, tvec, corners, depth_image, rs_camera, marker_size
):
    """Enhance pose estimation by incorporating depth information"""
    # Get 3D position from depth
    depth_position = get_marker_3d_position_from_depth(
        corners, depth_image, rs_camera
    )
    
    if depth_position is not None:
        # Convert from meters to millimeters to match marker size units
        depth_position_mm = depth_position * 1000
        
        # Use depth for Z coordinate, keep X,Y from solvePnP if reasonable
        enhanced_tvec = tvec.copy()
        enhanced_tvec[2] = depth_position_mm[2]
        
        # Optionally blend X,Y coordinates
        weight = 0.7  # Weight for depth-based position
        enhanced_tvec[0] = weight * depth_position_mm[0] + (1-weight) * tvec[0]
        enhanced_tvec[1] = weight * depth_position_mm[1] + (1-weight) * tvec[1]
        
        return enhanced_tvec
    
    return tvec

def main():
    # Initialize ROS node
    rospy.init_node('aruco_pose_publisher', anonymous=True)
    
    if args.use_realsense and not REALSENSE_AVAILABLE:
        rospy.logerror("RealSense requested but pyrealsense2 not available.")
        rospy.logerror("Install with: pip install pyrealsense2")
        return
    
    # Initialize ROS publisher
    pose_publisher = ArUcoPosePublisher(args.topic_name, args.frame_id)
    
    # Initialize camera
    if args.use_realsense:
        rospy.loginfo("Using RealSense depth camera")
        try:
            rs_camera = RealSenseCamera()
            K, dist = rs_camera.get_camera_matrix()
            cap = None
        except Exception as e:
            rospy.logerror(f"Failed to initialize RealSense camera: {e}")
            rospy.loginfo("Falling back to standard camera")
            rs_camera = None
            args.use_realsense = False  # Disable RealSense mode
    
    if not args.use_realsense:
        rospy.loginfo("Using standard camera")
        rs_camera = None
        # Read intrinsic parameters of the camera
        try:
            with np.load('bin/camera_matrix.npz') as X:
                K, dist, rvecs, tvecs = [X[i] for i in ('camera_matrix', 'dist', 'rvecs', 'tvecs')]
        except FileNotFoundError:
            rospy.logerror("Camera calibration file not found. Please calibrate camera first.")
            return
        
        # Define camera to use and set resolution and frame rate
        camera_indices = [8, 6, 4, 0, 1, 2, 3, 5, 7, 9]  # Start with likely color streams
        cap = None
        for camera_index in camera_indices:
            try:
                test_cap = cv2.VideoCapture(camera_index)
                if test_cap.isOpened():
                    test_cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    test_cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    ret, test_frame = test_cap.read()
                    if ret and test_frame is not None and len(test_frame.shape) == 3:
                        cap = test_cap
                        rospy.loginfo(f"Using camera index: {camera_index}")
                        rospy.loginfo(f"Frame shape: {test_frame.shape}")
                        break
                    test_cap.release()
            except Exception as e:
                rospy.logwarn(f"Error testing camera {camera_index}: {e}")
                if 'test_cap' in locals():
                    test_cap.release()
        
        if cap is None:
            rospy.logerror("No suitable camera found. Please check camera connection.")
            return
        
        cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc('M','J','P','G'))

    # Define the 4X4 bit ArUco tag
    ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
    
    # Create detector parameters for older OpenCV versions
    try:
        # Try newer OpenCV version (4.7+)
        aruco_detector = aruco.ArucoDetector(ARUCO_DICT)
        use_new_api = True
    except AttributeError:
        # Fall back to older OpenCV version
        aruco_detector = None
        detector_params = aruco.DetectorParameters_create()
        use_new_api = False
        rospy.loginfo("Using older OpenCV ArUco API")

    # Define coordinates in object coordinate space (3D space)
    obj_points = np.zeros((5, 3), np.float32)
    obj_points[1, 0], obj_points[1, 1], obj_points[2, 0] = -MARKER_SIZE/2, -MARKER_SIZE/2, MARKER_SIZE/2
    obj_points[2, 1], obj_points[3, 0], obj_points[3, 1] = -MARKER_SIZE/2, MARKER_SIZE/2, MARKER_SIZE/2
    obj_points[4, 0], obj_points[4, 1] = -MARKER_SIZE/2, MARKER_SIZE/2

    # 3D axis coordinates to be drawn on the ArUco marker 
    axis = np.float32([[45, 0, 0], [0, -45, 0], [0, 0, -45]]).reshape(-1, 3)

    # Rate limiting
    rate = rospy.Rate(args.publish_rate)

    try:
        while not rospy.is_shutdown():
            # Read frames
            if args.use_realsense:
                frame, depth_image = rs_camera.get_frames(timeout_ms=2000)
                if frame is None or depth_image is None:
                    rospy.logwarn(
                        "Failed to read frames from RealSense, skipping..."
                    )
                    continue
                ret = True
            else:
                ret, frame = cap.read()
                depth_image = None
                
            # Check if frame was read successfully
            if not ret or frame is None:
                rospy.logerror("Failed to read frame from camera")
                break

            # Convert image to gray scale
            frame_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            
            # Apply blacklist mask to remove false detection regions
            frame_gray = apply_blacklist_mask(frame_gray, blacklist_regions)
            
            # Optionally draw blacklist regions on display frame for visualization
            if args.show_gui and blacklist_regions:
                for x1, y1, x2, y2 in blacklist_regions:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)  # Red rectangle
                    cv2.putText(frame, "MASKED", (x1+5, y1+20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

            try:
                if use_new_api:
                    corners, ids, rejected = aruco_detector.detectMarkers(
                        frame_gray
                    )
                else:
                    corners, ids, rejected = aruco.detectMarkers(
                        frame_gray, ARUCO_DICT, parameters=detector_params
                    )
            except Exception as e:
                rospy.logwarn(f"Error in ArUco detection: {e}")
                continue
            
            # Verify at least one ArUco marker was detected
            marker_data_list = []  # Store data for all detected markers
            
            if len(corners) > 0 and ids is not None:
                aruco.drawDetectedMarkers(frame, corners)
                
                # Process up to max_markers detected markers
                num_markers_to_process = min(len(corners), args.max_markers)
                rospy.loginfo(f"Processing {num_markers_to_process} marker(s) out of {len(corners)} detected")
                
                for marker_idx in range(num_markers_to_process):
                    marker_corners = corners[marker_idx][0]  # Get the 4 corners of the marker
                    marker_id = int(ids[marker_idx][0]) if ids is not None else marker_idx
                    
                    # Center point between the 4 corners
                    aruco_center = np.asarray((
                        int((marker_corners[0][0] + marker_corners[2][0]) / 2),
                        int((marker_corners[0][1] + marker_corners[2][1]) / 2)
                    ))

                    # Draw axis and corners of the markers
                    marker_pose_found = False
                    realworld_tvec = None
                    rvec = None
                    
                    try:
                        if args.use_realsense and args.depth_only:
                            # Use depth-only position estimation
                            depth_position = get_marker_3d_position_from_depth(
                                [corners[marker_idx]], depth_image, rs_camera)
                            
                            if depth_position is not None:
                                # Convert to mm and create tvec
                                realworld_tvec = depth_position * 1000  # Convert to mm
                                
                                # For depth-only mode, we can't easily get rotation
                                # So we'll use a default or try to estimate from marker orientation
                                rvec = np.array([0.0, 0.0, 0.0])
                                tvec = realworld_tvec.copy()
                                
                                # Simple rotation estimation (this is approximate)
                                R = np.eye(3)
                                pitch, roll, yaw = 0.0, 0.0, 0.0
                                marker_pose_found = True
                            else:
                                rospy.loginfo(f"Could not get depth position for marker {marker_id}")
                        else:
                            # Standard solvePnP approach (enhanced mode)
                            # Use only the 4 corner points
                            corner_obj_points = np.array([
                                [-MARKER_SIZE/2, -MARKER_SIZE/2, 0],  # Top-left
                                [MARKER_SIZE/2, -MARKER_SIZE/2, 0],   # Top-right  
                                [MARKER_SIZE/2, MARKER_SIZE/2, 0],    # Bottom-right
                                [-MARKER_SIZE/2, MARKER_SIZE/2, 0]    # Bottom-left
                            ], dtype=np.float32)
                            
                            corner_img_points = marker_corners.astype(np.float32).reshape(-1, 1, 2)
                            
                            success, rvec, tvec = cv2.solvePnP(
                                corner_obj_points, 
                                corner_img_points, 
                                K, 
                                dist
                            )
                            if not success:
                                rospy.loginfo(f"solvePnP failed for marker {marker_id}")
                                continue
                            
                            # Enhance with depth information if available (ENHANCED MODE)
                            if args.use_realsense and depth_image is not None:
                                tvec = enhance_pose_with_depth(
                                    rvec,
                                    tvec,
                                    [corners[marker_idx]],
                                    depth_image,
                                    rs_camera,
                                    MARKER_SIZE,
                                )
                            
                            # Draw center point
                            cv2.circle(
                                frame, tuple(aruco_center), 5, GREEN, -1
                            )

                            # Draw 3D axis
                            img_pts, _ = cv2.projectPoints(
                                axis, rvec, tvec, K, dist
                            )
                            # Use the center point as the starting point for the axis
                            center_point_for_axis = aruco_center.reshape(1, -1)
                            aruco_axis.draw_axis(
                                frame, center_point_for_axis, img_pts
                            )

                            rvec_flipped = -rvec.ravel()
                            tvec_flipped = -tvec.ravel()

                            # Convert rvec to a rotation matrix, and then to Euler angles
                            R, _ = cv2.Rodrigues(rvec_flipped)
                            
                            # From image plane to world coordinates
                            realworld_tvec = np.dot(R, tvec_flipped)
                            realworld_tvec[1], realworld_tvec[2] = -realworld_tvec[1], -realworld_tvec[2]
                            
                            # Conversion euler angles in radians, and then to degrees
                            pitch, roll, yaw = rotm2euler.rotation_matrix_to_euler_angles(R)
                            pitch, roll, yaw = math.degrees(pitch), math.degrees(roll), math.degrees(yaw)
                            marker_pose_found = True
                        
                    except Exception as e:
                        rospy.logwarn(f'Error in pose estimation for marker {marker_id}: {e}')
                        continue
                    
                    # Only process if we found a valid marker pose
                    if marker_pose_found and realworld_tvec is not None and rvec is not None:
                        # Calculate marker area for fiducial message
                        marker_area = cv2.contourArea(marker_corners)
                        
                        # Store marker data for batch publishing
                        marker_data = {
                            'tvec': realworld_tvec,
                            'rvec': rvec,
                            'marker_id': marker_id,
                            'image_error': 0.0,  # Could calculate actual image error
                            'object_error': 0.0,  # Could calculate actual object error
                            'marker_area': marker_area
                        }
                        marker_data_list.append(marker_data)
                        
                        # Publish individual marker for backward compatibility (only first marker)
                        if marker_idx == 0:
                            pose_publisher.publish_pose(
                                realworld_tvec, 
                                rvec, 
                                marker_id=marker_id, 
                                image_error=0.0,
                                object_error=0.0,
                                marker_area=marker_area
                            )
                        
                        # Add depth information to display
                        if args.use_realsense and depth_image is not None:
                            depth_at_center = depth_image[
                                aruco_center[1], aruco_center[0]
                            ] * rs_camera.depth_scale
                            depth_text = f"Depth: {depth_at_center:.3f}m"
                            cv2.putText(
                                frame,
                                depth_text,
                                (aruco_center[0], aruco_center[1] - 20),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.5,
                                GREEN,
                                2,
                            )
                        
                        # Add pose information to display - offset for multiple markers
                        y_offset = 30 + (marker_idx * 25)
                        pose_text = f"ID:{marker_id} X:{realworld_tvec[0]:.1f} Y:{realworld_tvec[1]:.1f} Z:{realworld_tvec[2]:.1f}"
                        cv2.putText(frame, pose_text, (10, y_offset), 
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.6, GREEN, 2)
                
                # Publish all detected markers in a single FiducialTransformArray message
                if marker_data_list:
                    pose_publisher.publish_multiple_poses(marker_data_list)

            # Show the frame
            cv2.imshow('ArUco Pose Detection with ROS Publishing', frame)
            
            # Exit on 'q' key
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
                
            rate.sleep()

    except KeyboardInterrupt:
        rospy.loginfo("Shutting down ArUco pose publisher")
    finally:
        # Clean up
        if cap is not None:
            cap.release()
        if rs_camera is not None:
            rs_camera.release()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
