#!/usr/bin/env python3

import rospy
import cv2
import cv2.aruco as aruco
import numpy as np
import sys
import os
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import rotm2euler
import math
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import Header
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import tf.transformations as tf_trans
import tf2_ros
import tf2_geometry_msgs

class PBVSPosePublisher:
    def __init__(self):
        # Initialize ROS node
        rospy.init_node('pbvs_pose_publisher', anonymous=True)
        
        # Initialize camera capture variable
        self.cap = None
        
        # TF2 buffer and listener for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Publishers
        self.pose_pub = rospy.Publisher('/aruco_pose', PoseStamped, queue_size=10)
        self.image_pub = rospy.Publisher('/camera_image', Image, queue_size=1)
        
        # CV Bridge for image conversion
        self.bridge = CvBridge()
        
        # ArUco parameters (will be updated from calibration file if available)
        self.MARKER_SIZE = 21.25  # millimeters (default)
        self.ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
        
        # Create detector parameters - compatible with different OpenCV versions
        try:
            # For newer OpenCV versions (4.7+)
            aruco_params = aruco.DetectorParameters()
        except AttributeError:
            # For older OpenCV versions
            aruco_params = aruco.DetectorParameters_create()
        
        # Create ArUco detector - compatible with different OpenCV versions
        try:
            # For newer OpenCV versions (4.7+)
            self.aruco_detector = aruco.ArucoDetector(self.ARUCO_DICT, aruco_params)
        except AttributeError:
            # For older OpenCV versions, we'll use detectMarkers directly
            self.aruco_detector = None
            self.aruco_params = aruco_params
        
        # Load camera calibration
        self.calibration_loaded = False
        
        # Get the directory of this script to find the calibration file
        script_dir = os.path.dirname(os.path.abspath(__file__))
        calibration_path = os.path.join(script_dir, 'bin', 'camera_matrix.npz')
        
        try:
            with np.load(calibration_path) as X:
                self.K = X['camera_matrix']
                self.dist = X['dist']
                
                # Check if calibration file contains marker size information
                if 'marker_length_mm' in X:
                    self.MARKER_SIZE = float(X['marker_length_mm'])
                    rospy.loginfo(f"Using marker size from calibration: {self.MARKER_SIZE:.2f}mm")
                elif 'square_length_mm' in X:
                    # For older calibration files that might only have square size
                    # Note: This is a fallback, marker size should be used for individual marker detection
                    square_size = float(X['square_length_mm'])
                    rospy.logwarn(f"Only square size found in calibration ({square_size:.2f}mm), using default marker size")
                    rospy.logwarn("Consider re-calibrating to save proper marker size")
                else:
                    rospy.logwarn(f"No marker size in calibration file, using default: {self.MARKER_SIZE:.2f}mm")
                
            rospy.loginfo(f"Camera calibration loaded successfully from {calibration_path}")
            self.calibration_loaded = True
        except FileNotFoundError:
            rospy.logerr(f"Camera calibration file not found at {calibration_path}! Please run camera calibration first.")
            rospy.logerr("The node will continue running but pose estimation will not work without calibration.")
            # Initialize default values
            self.K = np.eye(3)
            self.dist = np.zeros((4, 1))
        
        # Define 3D object points for the ArUco marker (using actual marker size)
        self.obj_points = np.zeros((5, 3), np.float32)
        self.obj_points[1, 0], self.obj_points[1, 1], self.obj_points[2, 0] = -self.MARKER_SIZE/2, -self.MARKER_SIZE/2, self.MARKER_SIZE/2
        self.obj_points[2, 1], self.obj_points[3, 0], self.obj_points[3, 1] = -self.MARKER_SIZE/2, self.MARKER_SIZE/2, self.MARKER_SIZE/2
        self.obj_points[4, 0], self.obj_points[4, 1] = -self.MARKER_SIZE/2, self.MARKER_SIZE/2
        
        # Initialize camera
        if not self.init_camera():
            rospy.logerr("Failed to initialize camera. Exiting.")
            return
        
        # Check camera frame transform
        self.check_camera_frame_transform()
        
        # Rate for publishing
        self.rate = rospy.Rate(30)  # 30 Hz
        
        rospy.loginfo("PBVS Pose Publisher initialized")
    
    def init_camera(self):
        """Initialize the RGB camera with user selection"""
        # Scan for available cameras and let user select
        rospy.loginfo("Scanning for available cameras...")
        available_cameras = []
        
        # Test camera indices 0-15 to find working cameras
        for i in range(16):
            test_cap = cv2.VideoCapture(i)
            if test_cap.isOpened():
                ret, test_frame = test_cap.read()
                if ret and test_frame is not None:
                    # Get camera info if possible
                    width = int(test_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                    height = int(test_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                    fps = int(test_cap.get(cv2.CAP_PROP_FPS))
                    available_cameras.append({
                        'index': i,
                        'device': f'/dev/video{i}',
                        'resolution': f'{width}x{height}',
                        'fps': fps
                    })
                    rospy.loginfo(f"Found working camera at /dev/video{i} ({width}x{height} @ {fps}fps)")
                test_cap.release()
        
        if not available_cameras:
            rospy.logerr("No working cameras found!")
            return False
        
        # Display available cameras and let user choose
        print("\n[CAMERA SELECTION]")
        print("Available cameras:")
        for i, cam in enumerate(available_cameras):
            print(f"  {i+1}. {cam['device']} - {cam['resolution']} @ {cam['fps']}fps")
        
        while True:
            try:
                choice = input(f"\nSelect camera (1-{len(available_cameras)}) or 'q' to quit: ").strip()
                if choice.lower() == 'q':
                    rospy.loginfo("User quit camera selection")
                    return False
                
                choice_idx = int(choice) - 1
                if 0 <= choice_idx < len(available_cameras):
                    selected_camera = available_cameras[choice_idx]
                    camera_index = selected_camera['index']
                    rospy.loginfo(f"Selected camera {selected_camera['device']}")
                    break
                else:
                    print(f"[ERROR]: Please enter a number between 1 and {len(available_cameras)}")
            except ValueError:
                print("[ERROR]: Please enter a valid number or 'q' to quit")
        
        # Open the selected camera
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            rospy.logerr(f"Could not open selected camera {selected_camera['device']}")
            return False
        
        # Set camera properties
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('Y','U','Y','V'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        return True
    
    def check_camera_frame_transform(self):
        """Check and display the transform from camera_frame to base_link"""
        try:
            # Wait a bit for TF to be available
            rospy.sleep(1.0)
            
            # Check if transform exists from camera_frame to base_link
            if self.tf_buffer.can_transform('base_link', 'camera_frame', rospy.Time(0), rospy.Duration(2.0)):
                transform = self.tf_buffer.lookup_transform('base_link', 'camera_frame', rospy.Time(0))
                
                # Extract position and orientation
                pos = transform.transform.translation
                rot = transform.transform.rotation
                
                # Convert quaternion to Euler angles for easier reading
                euler = tf_trans.euler_from_quaternion([rot.x, rot.y, rot.z, rot.w])
                roll_deg = math.degrees(euler[0])
                pitch_deg = math.degrees(euler[1])
                yaw_deg = math.degrees(euler[2])
                
                rospy.loginfo("=" * 60)
                rospy.loginfo("CAMERA FRAME TRANSFORM INFO")
                rospy.loginfo("=" * 60)
                rospy.loginfo(f"Transform from 'base_link' to 'camera_frame':")
                rospy.loginfo(f"Position (meters):")
                rospy.loginfo(f"  X: {pos.x:.4f}")
                rospy.loginfo(f"  Y: {pos.y:.4f}")
                rospy.loginfo(f"  Z: {pos.z:.4f}")
                rospy.loginfo(f"Orientation (degrees):")
                rospy.loginfo(f"  Roll:  {roll_deg:.2f}")
                rospy.loginfo(f"  Pitch: {pitch_deg:.2f}")
                rospy.loginfo(f"  Yaw:   {yaw_deg:.2f}")
                rospy.loginfo(f"Quaternion:")
                rospy.loginfo(f"  X: {rot.x:.4f}")
                rospy.loginfo(f"  Y: {rot.y:.4f}")
                rospy.loginfo(f"  Z: {rot.z:.4f}")
                rospy.loginfo(f"  W: {rot.w:.4f}")
                rospy.loginfo("=" * 60)
                
            else:
                rospy.logwarn("Cannot find transform from 'base_link' to 'camera_frame'")
                rospy.logwarn("Available frames might include:")
                # Get available frames
                frame_list = self.tf_buffer.all_frames_as_string()
                rospy.logwarn(frame_list)
                
        except Exception as e:
            rospy.logwarn(f"Error checking camera frame transform: {e}")
            rospy.logwarn("This might be normal if no static transform publisher is running")
    
    def euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion"""
        # Convert degrees to radians
        roll_rad = math.radians(roll)
        pitch_rad = math.radians(pitch)
        yaw_rad = math.radians(yaw)
        
        # Create quaternion from Euler angles
        quat = tf_trans.quaternion_from_euler(roll_rad, pitch_rad, yaw_rad)
        return Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
    def validate_pose(self, position, rotation_euler, marker_id):
        """Validate if the calculated pose makes sense"""
        x, y, z = position
        roll, pitch, yaw = rotation_euler
        
        # Distance from camera
        distance = math.sqrt(x**2 + y**2 + z**2)
        
        # Basic sanity checks
        warnings = []
        
        # Check if marker is too close or too far
        if distance < 50:  # Less than 5cm
            warnings.append(f"Marker {marker_id} very close: {distance:.1f}mm")
        elif distance > 5000:  # More than 5m
            warnings.append(f"Marker {marker_id} very far: {distance:.1f}mm")
        
        # Check for extreme rotations
        if abs(roll) > 170 or abs(pitch) > 170 or abs(yaw) > 170:
            warnings.append(f"Marker {marker_id} extreme rotation: R{roll:.1f}° P{pitch:.1f}° Y{yaw:.1f}°")
        
        # Check if Z is negative (marker behind camera)
        if z < 0:
            warnings.append(f"Marker {marker_id} behind camera: Z={z:.1f}mm")
        
        # Log warnings
        for warning in warnings:
            rospy.logwarn_throttle(2.0, warning)
        
        return len(warnings) == 0  # Return True if no warnings
    
    def detect_and_publish_pose(self):
        """Main loop to detect ArUco markers and publish poses"""
        while not rospy.is_shutdown():
            if self.cap is None:
                rospy.logerr("Camera not initialized")
                break
            
            # Read frame from camera
            ret, frame = self.cap.read()
            if not ret or frame is None:
                rospy.logwarn("Failed to read frame from camera")
                continue
            
            # Convert to grayscale for ArUco detection
            frame_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            
            # Detect ArUco markers - compatible with different OpenCV versions
            if self.aruco_detector is not None:
                # For newer OpenCV versions (4.7+)
                corners, ids, rejected = self.aruco_detector.detectMarkers(frame_gray)
            else:
                # For older OpenCV versions
                corners, ids, rejected = aruco.detectMarkers(frame_gray, self.ARUCO_DICT, parameters=self.aruco_params)
            
            # Process detected markers
            if len(corners) > 0 and ids is not None:
                # Draw detected markers on image
                aruco.drawDetectedMarkers(frame, corners)
                
                for i, marker_id in enumerate(ids.flatten()):
                    try:
                        # Only perform pose estimation if calibration is loaded
                        if not self.calibration_loaded:
                            rospy.logwarn_throttle(5, "Skipping pose estimation - camera calibration not loaded")
                            continue
                            
                        # Get marker corners
                        marker_corners = corners[i][0]
                        
                        # Calculate center point
                        aruco_center = np.mean(marker_corners, axis=0).astype(int)
                        
                        # Create new corners array with center point
                        new_corners = np.vstack((aruco_center, marker_corners))
                        
                        # Solve PnP to get pose
                        success, rvec, tvec = cv2.solvePnP(
                            self.obj_points, 
                            new_corners, 
                            self.K, 
                            self.dist
                        )
                        
                        if success:
                            # Flip vectors for correct coordinate system
                            rvec_flipped = -rvec.ravel()
                            tvec_flipped = -tvec.ravel()
                            
                            # Convert to rotation matrix
                            R, _ = cv2.Rodrigues(rvec_flipped)
                            
                            # Transform to world coordinates
                            realworld_tvec = np.dot(R, tvec_flipped)
                            realworld_tvec[1], realworld_tvec[2] = -realworld_tvec[1], -realworld_tvec[2]
                            
                            # Convert rotation matrix to Euler angles
                            pitch, roll, yaw = rotm2euler.rotation_matrix_to_euler_angles(R)
                            pitch, roll, yaw = math.degrees(pitch), math.degrees(roll), math.degrees(yaw)
                            
                            # Validate the calculated pose
                            pose_valid = self.validate_pose(realworld_tvec, (roll, pitch, yaw), marker_id)
                            
                            # Create and publish PoseStamped message
                            pose_msg = PoseStamped()
                            pose_msg.header = Header()
                            pose_msg.header.stamp = rospy.Time.now()
                            pose_msg.header.frame_id = "camera_frame"
                            
                            # Set position (convert mm to meters)
                            pose_msg.pose.position = Point(
                                x=realworld_tvec[0] / 1000.0,  # mm to m
                                y=realworld_tvec[1] / 1000.0,  # mm to m
                                z=realworld_tvec[2] / 1000.0   # mm to m
                            )
                            
                            # Set orientation (quaternion)
                            pose_msg.pose.orientation = self.euler_to_quaternion(roll, pitch, yaw)
                            
                            # Publish pose
                            self.pose_pub.publish(pose_msg)
                            
                            # Log detailed pose information for debugging
                            rospy.loginfo_throttle(1.0, 
                                f"Marker {marker_id}: Pos({realworld_tvec[0]:.1f}, {realworld_tvec[1]:.1f}, {realworld_tvec[2]:.1f})mm "
                                f"Rot({roll:.1f}, {pitch:.1f}, {yaw:.1f})deg"
                            )
                            
                            # Additional debug information (uncomment for detailed debugging)
                            # rospy.loginfo(f"Raw rvec: {rvec.ravel()}")
                            # rospy.loginfo(f"Raw tvec: {tvec.ravel()}")
                            # rospy.loginfo(f"Flipped rvec: {rvec_flipped}")
                            # rospy.loginfo(f"Flipped tvec: {tvec_flipped}")
                            # rospy.loginfo(f"Rotation matrix:\n{R}")
                            # rospy.loginfo(f"Distance from camera: {np.linalg.norm(realworld_tvec):.1f}mm")
                            
                            # Draw coordinate axes on the marker
                            axis_points = np.float32([[30, 0, 0], [0, -30, 0], [0, 0, -30]]).reshape(-1, 3)
                            img_pts, _ = cv2.projectPoints(axis_points, rvec, tvec, self.K, self.dist)
                            
                            # Draw axes from the center of the marker
                            center_point = tuple(aruco_center)
                            img_pts = np.int32(img_pts).reshape(-1, 2)
                            
                            # X-axis (red), Y-axis (green), Z-axis (blue)
                            cv2.line(frame, center_point, tuple(img_pts[0]), (0, 0, 255), 3)  # X - Red
                            cv2.line(frame, center_point, tuple(img_pts[1]), (0, 255, 0), 3)  # Y - Green
                            cv2.line(frame, center_point, tuple(img_pts[2]), (255, 0, 0), 3)  # Z - Blue
                            
                    except Exception as e:
                        rospy.logwarn(f"Error processing marker {marker_id}: {e}")
            
            # Publish camera image
            try:
                image_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
                image_msg.header.stamp = rospy.Time.now()
                image_msg.header.frame_id = "camera_frame"
                self.image_pub.publish(image_msg)
            except Exception as e:
                rospy.logwarn(f"Error publishing image: {e}")
            
            # Sleep to maintain rate
            self.rate.sleep()
    
    def cleanup(self):
        """Cleanup resources"""
        if self.cap is not None:
            self.cap.release()
        cv2.destroyAllWindows()

def main():
    try:
        pbvs_publisher = PBVSPosePublisher()
        if pbvs_publisher.cap is not None:  # Check if camera was successfully initialized
            pbvs_publisher.detect_and_publish_pose()
        else:
            rospy.logerr("Camera initialization failed. Cannot proceed.")
    except rospy.ROSInterruptException:
        rospy.loginfo("PBVS Pose Publisher interrupted")
    except Exception as e:
        rospy.logerr(f"Error in PBVS Pose Publisher: {e}")
    finally:
        if 'pbvs_publisher' in locals():
            pbvs_publisher.cleanup()

if __name__ == '__main__':
    main()