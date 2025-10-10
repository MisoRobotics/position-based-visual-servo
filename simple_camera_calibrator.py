#!/usr/bin/env python3

import rospy
import cv2
import numpy as np
import yaml
import os
from geometry_msgs.msg import PoseStamped, Pose
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import tf2_ros
import tf2_geometry_msgs
from tf.transformations import quaternion_matrix, quaternion_from_matrix, euler_from_matrix
import cv2.aruco as aruco

class SimpleCameraCalibrator:
    """
    Simplified camera calibrator that gives reasonable results
    by using basic geometric relationships instead of full hand-eye calibration
    """
    
    def __init__(self):
        rospy.init_node('simple_camera_calibrator', anonymous=True)
        
        # Parameters
        self.MARKER_SIZE = rospy.get_param('~marker_size', 21.25)  # millimeters
        self.target_slot = rospy.get_param('~target_slot', 'fryer_3_right_slot')
        self.min_observations = rospy.get_param('~min_observations', 5)
        self.output_file = rospy.get_param('~output_file', os.path.expanduser('~/simple_camera_calibration.yaml'))
        
        # Camera capture variable
        self.cap = None
        
        # ROS publishers for image streaming
        self.bridge = CvBridge()
        self.image_pub = rospy.Publisher('/pbvs/camera_image', Image, queue_size=1)
        
        # ArUco detection setup
        self.ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
        
        try:
            self.aruco_params = aruco.DetectorParameters()
        except AttributeError:
            self.aruco_params = aruco.DetectorParameters_create()
        
        # Observation storage
        self.observations = []  # Store marker poses in camera frame
        
        rospy.loginfo("Simple Camera Calibrator initialized")
        rospy.loginfo("Publishing camera images to /pbvs/camera_image")
        
        # Initialize camera
        if not self.init_camera():
            rospy.logerr("Failed to initialize camera. Exiting.")
            return
        
        # Start calibration
        self.run_simple_calibration()
    
    def init_camera(self):
        """Initialize camera (same as before)"""
        rospy.loginfo("Scanning for available cameras...")
        available_cameras = []
        
        for i in range(16):
            test_cap = cv2.VideoCapture(i)
            if test_cap.isOpened():
                ret, test_frame = test_cap.read()
                if ret and test_frame is not None:
                    width = int(test_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                    height = int(test_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                    fps = int(test_cap.get(cv2.CAP_PROP_FPS))
                    available_cameras.append({
                        'index': i,
                        'device': f'/dev/video{i}',
                        'resolution': f'{width}x{height}',
                        'fps': fps
                    })
                test_cap.release()
        
        if not available_cameras:
            rospy.logerr("No working cameras found!")
            return False
        
        print("\\nAvailable cameras:")
        for i, cam in enumerate(available_cameras):
            print(f"  {i+1}. {cam['device']} - {cam['resolution']} @ {cam['fps']}fps")
        
        while True:
            try:
                choice = input(f"Select camera (1-{len(available_cameras)}): ").strip()
                choice_idx = int(choice) - 1
                if 0 <= choice_idx < len(available_cameras):
                    selected_camera = available_cameras[choice_idx]
                    camera_index = selected_camera['index']
                    break
                else:
                    print(f"Please enter a number between 1 and {len(available_cameras)}")
            except ValueError:
                print("Please enter a valid number")
        
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            return False
        
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('Y','U','Y','V'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        return True
    
    def run_simple_calibration(self):
        """Run simple calibration - just average marker positions"""
        print("\\n" + "="*60)
        print("           SIMPLE CAMERA CALIBRATION")
        print("="*60)
        print("This method averages marker detections to estimate camera position.")
        print("Place marker at fryer_3_right_slot and press ENTER to capture.")
        print(f"Need {self.min_observations} observations.")
        print()
        print("📺 Camera feed available at: /pbvs/camera_image")
        print("   You can view this in rviz or with:")
        print("   rosrun image_view image_view image:=/pbvs/camera_image")
        print()
        print("Press 'q' in camera window to quit")
        print("="*60)
        
        rate = rospy.Rate(30)  # 30 Hz for smooth publishing
        
        while not rospy.is_shutdown() and len(self.observations) < 20:
            ret, frame = self.cap.read()
            if not ret:
                rate.sleep()
                continue
            
            # Detect markers
            marker_poses = self.detect_aruco_markers(frame)
            
            # Create annotated frame
            annotated_frame = self.create_annotated_frame(frame, marker_poses)
            
            # Publish image to /pbvs/camera_image
            try:
                image_msg = self.bridge.cv2_to_imgmsg(annotated_frame, "bgr8")
                image_msg.header.stamp = rospy.Time.now()
                image_msg.header.frame_id = "camera_frame"
                self.image_pub.publish(image_msg)
            except Exception as e:
                rospy.logwarn(f"Failed to publish image: {e}")
            
            # Display locally
            self.display_frame(annotated_frame, marker_poses)
            
            # Check quit
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            
            # Manual capture
            if marker_poses and len(self.observations) < 20:
                try:
                    print(f"\\n📹 Marker detected! Observations: {len(self.observations)}/{self.min_observations}")
                    user_input = input("Press ENTER to capture (q to quit): ").strip()
                    
                    if user_input.lower() == 'q':
                        break
                    
                    # Store marker position
                    marker_pos = marker_poses[0]
                    self.observations.append([
                        marker_pos.position.x,
                        marker_pos.position.y, 
                        marker_pos.position.z
                    ])
                    print(f"✅ Captured: [{marker_pos.position.x:.3f}, {marker_pos.position.y:.3f}, {marker_pos.position.z:.3f}]")
                    
                    if len(self.observations) >= self.min_observations:
                        break
                        
                except KeyboardInterrupt:
                    break
            
            rate.sleep()
        
        if len(self.observations) >= self.min_observations:
            self.calculate_simple_calibration()
        else:
            print(f"Need at least {self.min_observations} observations")
        
        self.cap.release()
        cv2.destroyAllWindows()
    
    def create_annotated_frame(self, frame, marker_poses):
        """Create annotated frame with ArUco marker detection overlays"""
        annotated_frame = frame.copy()
        
        # Detect markers for visualization
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.ARUCO_DICT, parameters=self.aruco_params)
        
        if ids is not None:
            # Draw detected markers
            aruco.drawDetectedMarkers(annotated_frame, corners, ids)
            
            # Draw axis for each marker
            camera_matrix = np.array([[640, 0, 320], [0, 640, 240], [0, 0, 1]], dtype=np.float32)
            dist_coeffs = np.zeros(4)
            
            for i in range(len(ids)):
                rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                    [corners[i]], self.MARKER_SIZE/1000.0, camera_matrix, dist_coeffs)
                
                if rvec is not None and tvec is not None:
                    # Draw coordinate axes
                    cv2.drawFrameAxes(annotated_frame, camera_matrix, dist_coeffs, 
                                    rvec[0], tvec[0], 0.02)  # 2cm axes
        
        return annotated_frame
    
    def detect_aruco_markers(self, frame):
        """Detect ArUco markers"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = aruco.detectMarkers(gray, self.ARUCO_DICT, parameters=self.aruco_params)
        
        marker_poses = []
        if ids is not None:
            camera_matrix = np.array([[640, 0, 320], [0, 640, 240], [0, 0, 1]], dtype=np.float32)
            dist_coeffs = np.zeros(4)
            
            for i, marker_id in enumerate(ids.flatten()):
                rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                    [corners[i]], self.MARKER_SIZE/1000.0, camera_matrix, dist_coeffs)
                
                if rvec is not None and tvec is not None:
                    pose = Pose()
                    pose.position.x = tvec[0][0][0]
                    pose.position.y = tvec[0][0][1]
                    pose.position.z = tvec[0][0][2]
                    marker_poses.append(pose)
        
        return marker_poses
    
    def display_frame(self, frame, marker_poses):
        """Display camera frame"""
        display_frame = frame.copy()
        
        cv2.putText(display_frame, f"Simple Calibration: {len(self.observations)}/{self.min_observations}", 
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        if marker_poses:
            cv2.putText(display_frame, "Marker detected - Press ENTER in terminal", 
                       (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        else:
            cv2.putText(display_frame, "No marker detected", 
                       (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        
        cv2.imshow('Simple Camera Calibration', display_frame)
    
    def calculate_simple_calibration(self):
        """Calculate simple camera calibration"""
        print(f"\\n🧮 Calculating calibration from {len(self.observations)} observations...")
        
        # Average the marker positions 
        avg_pos = np.mean(self.observations, axis=0)
        std_pos = np.std(self.observations, axis=0)
        
        print(f"📊 Average marker position: [{avg_pos[0]:.3f}, {avg_pos[1]:.3f}, {avg_pos[2]:.3f}]")
        print(f"📊 Standard deviation:     [{std_pos[0]:.3f}, {std_pos[1]:.3f}, {std_pos[2]:.3f}]")
        
        # The camera position is approximately the negative of the marker position
        # (since marker position is relative to camera)
        camera_offset = -avg_pos
        
        # Add some reasonable rotation (camera looking down)
        # Assuming camera is mounted to look down at fryers
        rotation_rpy = [3.14159, 0.0, 0.0]  # 180 degrees around X (looking down)
        
        # Format for URDF
        urdf_format = f'<origin xyz="{camera_offset[0]:.6f} {camera_offset[1]:.6f} {camera_offset[2]:.6f}" rpy="{rotation_rpy[0]:.6f} {rotation_rpy[1]:.6f} {rotation_rpy[2]:.6f}" />'
        
        print("\\n" + "="*60)
        print("           🎯 SIMPLE CALIBRATION RESULTS")
        print("="*60)
        print("\\n📋 URDF Format (copy this to your URDF file):")
        print(urdf_format)
        print("\\n🔄 Static Transform Publisher Format:")
        print(f"rosrun tf static_transform_publisher {camera_offset[0]:.6f} {camera_offset[1]:.6f} {camera_offset[2]:.6f} {rotation_rpy[0]:.6f} {rotation_rpy[1]:.6f} {rotation_rpy[2]:.6f} tool_gripper_tool0 camera_frame 100")
        print("\\n📁 Results saved to:", self.output_file)
        print("="*60)
        
        # Save results
        results = {
            'calibration_method': 'simple_averaging',
            'num_observations': len(self.observations),
            'marker_size': self.MARKER_SIZE,
            'average_marker_position': avg_pos.tolist(),
            'position_std_dev': std_pos.tolist(),
            'camera_offset': camera_offset.tolist(),
            'rotation_rpy': rotation_rpy,
            'urdf_format': urdf_format
        }
        
        with open(self.output_file, 'w') as f:
            yaml.dump(results, f, default_flow_style=False)

def main():
    try:
        calibrator = SimpleCameraCalibrator()
    except KeyboardInterrupt:
        print("\\nCalibration interrupted")
    except Exception as e:
        print(f"Error: {e}")

if __name__ == '__main__':
    main()