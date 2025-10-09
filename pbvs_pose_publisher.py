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

class PBVSPosePublisher:
    def __init__(self):
        # Initialize ROS node
        rospy.init_node('pbvs_pose_publisher', anonymous=True)
        
        # Initialize camera capture variable
        self.cap = None
        
        # Publishers
        self.pose_pub = rospy.Publisher('/aruco_pose', PoseStamped, queue_size=10)
        self.image_pub = rospy.Publisher('/camera_image', Image, queue_size=1)
        
        # CV Bridge for image conversion
        self.bridge = CvBridge()
        
        # ArUco parameters
        self.MARKER_SIZE = 21.5  # millimeters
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
            rospy.loginfo(f"Camera calibration loaded successfully from {calibration_path}")
            self.calibration_loaded = True
        except FileNotFoundError:
            rospy.logerr(f"Camera calibration file not found at {calibration_path}! Please run camera calibration first.")
            rospy.logerr("The node will continue running but pose estimation will not work without calibration.")
            # Initialize default values
            self.K = np.eye(3)
            self.dist = np.zeros((4, 1))
        
        # Define 3D object points for the ArUco marker
        self.obj_points = np.zeros((5, 3), np.float32)
        self.obj_points[1, 0], self.obj_points[1, 1], self.obj_points[2, 0] = -self.MARKER_SIZE/2, -self.MARKER_SIZE/2, self.MARKER_SIZE/2
        self.obj_points[2, 1], self.obj_points[3, 0], self.obj_points[3, 1] = -self.MARKER_SIZE/2, self.MARKER_SIZE/2, self.MARKER_SIZE/2
        self.obj_points[4, 0], self.obj_points[4, 1] = -self.MARKER_SIZE/2, self.MARKER_SIZE/2
        
        # Initialize camera
        self.init_camera()
        
        # Rate for publishing
        self.rate = rospy.Rate(30)  # 30 Hz
        
        rospy.loginfo("PBVS Pose Publisher initialized")
    
    def init_camera(self):
        """Initialize the RGB camera"""
        rgb_camera_indices = [4, 2, 1, 3, 5]  # Prioritize RGB cameras
        self.cap = None
        
        for camera_index in rgb_camera_indices:
            cap = cv2.VideoCapture(camera_index)
            if cap.isOpened():
                ret, test_frame = cap.read()
                if ret and test_frame is not None:
                    rospy.loginfo(f"Successfully opened RGB camera at index {camera_index}")
                    self.cap = cap
                    break
                else:
                    cap.release()
            else:
                rospy.loginfo(f"Could not open camera at index {camera_index}")
        
        if self.cap is None:
            rospy.logerr("Could not open any RGB camera device")
            return False
        
        # Set camera properties
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('Y','U','Y','V'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        return True
    
    def euler_to_quaternion(self, roll, pitch, yaw):
        """Convert Euler angles to quaternion"""
        # Convert degrees to radians
        roll_rad = math.radians(roll)
        pitch_rad = math.radians(pitch)
        yaw_rad = math.radians(yaw)
        
        # Create quaternion from Euler angles
        quat = tf_trans.quaternion_from_euler(roll_rad, pitch_rad, yaw_rad)
        return Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
    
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
                            
                            # Log pose information
                            rospy.loginfo_throttle(1.0, 
                                f"Marker {marker_id}: Pos({realworld_tvec[0]:.1f}, {realworld_tvec[1]:.1f}, {realworld_tvec[2]:.1f})mm "
                                f"Rot({roll:.1f}, {pitch:.1f}, {yaw:.1f})deg"
                            )
                            
                            # Draw coordinate axes on the marker
                            axis_points = np.float32([[30, 0, 0], [0, -30, 0], [0, 0, -30]]).reshape(-1, 3)
                            img_pts, _ = cv2.projectPoints(axis_points, rvec, tvec, self.K, self.dist)
                            
                            # Draw axes
                            corner = tuple(marker_corners[0].astype(int))
                            img_pts = np.int32(img_pts).reshape(-1, 2)
                            
                            # X-axis (red), Y-axis (green), Z-axis (blue)
                            cv2.line(frame, corner, tuple(img_pts[0]), (0, 0, 255), 3)  # X - Red
                            cv2.line(frame, corner, tuple(img_pts[1]), (0, 255, 0), 3)  # Y - Green
                            cv2.line(frame, corner, tuple(img_pts[2]), (255, 0, 0), 3)  # Z - Blue
                            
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
        pbvs_publisher.detect_and_publish_pose()
    except rospy.ROSInterruptException:
        rospy.loginfo("PBVS Pose Publisher interrupted")
    except Exception as e:
        rospy.logerr(f"Error in PBVS Pose Publisher: {e}")
    finally:
        if 'pbvs_publisher' in locals():
            pbvs_publisher.cleanup()

if __name__ == '__main__':
    main()