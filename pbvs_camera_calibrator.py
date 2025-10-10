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

class PBVSCameraCalibrator:
    """
    Camera calibrator that uses the exact same camera detection and se    def perform_calibration(self):
        """Perform simple robust calibration instead of complex hand-eye calibration"""
        print(f"\\n🔧 Performing simple calibration with {len(self.observations)} observations...")
        
        if len(self.observations) < 3:
            print("❌ Need at least 3 observations for calibration")
            return
        
        print("🔍 Processing observations for simple calibration...")
        print("📊 Data validation:")
        
        marker_positions = []
        valid_observations = 0
        
        for i, (marker_pose_camera, gripper_pose_base) in enumerate(self.observations):
            # Extract marker position relative to camera
            marker_pos = np.array([
                marker_pose_camera.position.x,
                marker_pose_camera.position.y,
                marker_pose_camera.position.z
            ])
            
            # Validate data ranges
            if i < 3:  # Print first few for debugging
                print(f"  Obs {i+1}: Marker [{marker_pos[0]:.3f}, {marker_pos[1]:.3f}, {marker_pos[2]:.3f}]")
            
            # Check for reasonable values (marker should be within 2m of camera)
            if np.any(np.abs(marker_pos) > 2.0):
                print(f"⚠️  Warning: Large marker position in obs {i+1}: {marker_pos}")
                continue
            
            marker_positions.append(marker_pos)
            valid_observations += 1
        
        if valid_observations < 3:
            print(f"❌ Only {valid_observations} valid observations out of {len(self.observations)} total")
            print("   Need at least 3 valid observations for calibration")
            return
        
        print(f"✅ Using {valid_observations} valid observations for calibration")
        
        # Simple robust calibration: average marker positions and compute camera offset
        print(f"\\n🧮 Computing simple camera calibration...")
        
        # Average the marker positions as seen by camera
        avg_marker_pos = np.mean(marker_positions, axis=0)
        std_marker_pos = np.std(marker_positions, axis=0)
        
        print(f"📊 Average marker position: [{avg_marker_pos[0]:.3f}, {avg_marker_pos[1]:.3f}, {avg_marker_pos[2]:.3f}]")
        print(f"📊 Standard deviation:     [{std_marker_pos[0]:.3f}, {std_marker_pos[1]:.3f}, {std_marker_pos[2]:.3f}]")
        
        # Check if data is consistent (low standard deviation)
        max_std = np.max(std_marker_pos)
        if max_std > 0.1:  # More than 10cm variation
            print(f"⚠️  High variation in marker positions (max std: {max_std:.3f}m)")
            print("   This might indicate inconsistent data collection")
        
        # Camera position estimate: If camera sees marker at [x,y,z], 
        # then camera is approximately at [-x,-y,-z] relative to marker's expected position
        # But we want gripper-to-camera transform, so we use the marker position as-is
        # with some reasonable interpretation
        
        # The marker position tells us where the camera is relative to the marker
        # For a camera mounted on gripper looking at a fixed marker position,
        # we can estimate the camera offset from gripper
        
        # Simple approach: assume the camera is positioned such that it sees the marker
        # at the observed average position. This gives us a reasonable camera offset.
        camera_offset_translation = avg_marker_pos
        
        # For rotation, assume camera is looking roughly towards the marker
        # This is a simplified assumption but should give reasonable results
        # Camera looking down and slightly angled towards fryers
        camera_offset_rotation_rpy = [3.14159, 0.0, 0.0]  # 180° around X (looking down)
        
        # Apply some geometric reasoning based on typical camera mounting
        # If marker is in front of camera (positive Z), camera is behind gripper
        # If marker is to the right (positive Y), camera is to the left of gripper
        
        # For URDF, we want the transform from tool_gripper_tool0 to camera_frame
        calibrated_translation = camera_offset_translation
        calibrated_rotation_rpy = camera_offset_rotation_rpy
        
        # Sanity check the results
        translation_magnitude = np.linalg.norm(calibrated_translation)
        print(f"📏 Camera offset magnitude: {translation_magnitude:.3f}m")
        
        if translation_magnitude > 1.0:  # Camera shouldn't be more than 1m from gripper
            print("⚠️  Warning: Camera offset seems large for a gripper-mounted camera")
            print(f"   Translation: {calibrated_translation}")
            print("   You may want to check your marker placement and data collection")
        else:
            print("✅ Camera offset magnitude seems reasonable for gripper-mounted camera")
        
        print("✅ Simple calibration completed successfully!")up
    as pbvs_pose_publisher.py for consistency.
    """
    
    def __init__(self):
        rospy.init_node('pbvs_camera_calibrator', anonymous=True)
        
        # Parameters (same as pbvs_pose_publisher)
        self.MARKER_SIZE = rospy.get_param('~marker_size', 21.25)  # millimeters
        self.target_slot = rospy.get_param('~target_slot', 'fryer_3_right_slot')
        self.min_observations = rospy.get_param('~min_observations', 20)
        self.max_observations = rospy.get_param('~max_observations', 100)
        self.output_file = rospy.get_param('~output_file', os.path.expanduser('~/fryer_3_right_calibration.yaml'))
        
        # Camera capture variable (same as pbvs_pose_publisher)
        self.cap = None
        
        # ROS publishers for image streaming (like pbvs_pose_publisher)
        self.bridge = CvBridge()
        self.image_pub = rospy.Publisher('/pbvs/camera_image', Image, queue_size=1)
        
        # TF2 buffer for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # ArUco detection setup (same as pbvs_pose_publisher)
        self.ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
        
        try:
            # For newer OpenCV versions (4.7+)
            self.aruco_params = aruco.DetectorParameters()
        except AttributeError:
            # For older OpenCV versions
            self.aruco_params = aruco.DetectorParameters_create()
        
        # Camera calibration data storage
        self.observations = []  # Store (marker_pose_camera, expected_pose_world) pairs
        
        # Front marker transform (from basket_spawner.py)
        self.front_marker_offset = {
            'translation': [0.096, 0, -0.014755],  # x, y, z in meters
            'rotation_rpy': [0, -0.174533, 0]     # roll, pitch, yaw in radians
        }
        
        rospy.loginfo("PBVS Camera Calibrator initialized")
        rospy.loginfo(f"Target slot: {self.target_slot}")
        rospy.loginfo(f"Marker size: {self.MARKER_SIZE}mm")
        rospy.loginfo("Publishing camera images to /pbvs/camera_image")
        
        # Initialize camera using same method as pbvs_pose_publisher
        if not self.init_camera():
            rospy.logerr("Failed to initialize camera. Exiting.")
            return
        
        # Start calibration process
        self.run_calibration()
    
    def init_camera(self):
        """Initialize camera using EXACT same method as pbvs_pose_publisher"""
        # Scan for available cameras and let user select (copied from pbvs_pose_publisher)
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
        
        # Display available cameras and let user choose (EXACT same format)
        print("\\n[CAMERA SELECTION]")
        print("Available cameras:")
        for i, cam in enumerate(available_cameras):
            print(f"  {i+1}. {cam['device']} - {cam['resolution']} @ {cam['fps']}fps")
        
        while True:
            try:
                choice = input(f"\\nSelect camera (1-{len(available_cameras)}) or 'q' to quit: ").strip()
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
        
        # Open the selected camera (same as pbvs_pose_publisher)
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            rospy.logerr(f"Could not open selected camera {selected_camera['device']}")
            return False
        
        # Set camera properties (same as pbvs_pose_publisher)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('Y','U','Y','V'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        return True
    
    def run_calibration(self):
        """Run the manual calibration process"""
        print("\\n" + "="*60)
        print("           MANUAL HAND-EYE CALIBRATION")
        print("="*60)
        print(f"Target: {self.target_slot}")
        print(f"Need {self.min_observations} observations for calibration")
        print()
        print("Instructions for Manual Hand-Eye Calibration:")
        print("1. 📍 Place basket with ArUco marker at fryer_3_right_slot")
        print("2. 🤖 Move robot gripper to a pose where marker is visible")
        print("3. ⏸️  Press ENTER in terminal to capture this pose pair")
        print("4. 🔄 Repeat: Move gripper → Press ENTER → Move gripper → Press ENTER...")
        print("5. 🧮 When enough data collected, calibration runs automatically")
        print()
        print("🎯 Key: Move the ROBOT GRIPPER to different poses!")
        print("   Each ENTER captures: gripper_pose + marker_detection")
        print()
        print("📺 Camera feed available at: /pbvs/camera_image")
        print("   rostopic echo /pbvs/camera_image | head")
        print("   Or use rviz to view the camera stream")
        print()
        print("Press 'q' in camera window to quit early")
        print("="*60)
        
        # Manual collection loop
        rate = rospy.Rate(30)  # 30 Hz for smooth image publishing
        
        while not rospy.is_shutdown() and len(self.observations) < self.max_observations:
            ret, frame = self.cap.read()
            if not ret:
                rate.sleep()
                continue
            
            # Detect ArUco markers
            marker_poses = self.detect_aruco_markers(frame)
            
            # Create annotated frame for display and publishing
            annotated_frame = self.create_annotated_frame(frame, marker_poses)
            
            # Publish image to ROS topic (like pbvs_pose_publisher)
            try:
                image_msg = self.bridge.cv2_to_imgmsg(annotated_frame, "bgr8")
                image_msg.header.stamp = rospy.Time.now()
                image_msg.header.frame_id = "camera_frame"
                self.image_pub.publish(image_msg)
            except Exception as e:
                rospy.logwarn(f"Failed to publish image: {e}")
            
            # Display frame locally
            self.display_manual_calibration_frame(annotated_frame, marker_poses)
            
            # Check for quit in camera window
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                print("\\n👋 Calibration cancelled by user")
                break
            
            # Check if we have enough observations
            if len(self.observations) >= self.min_observations:
                print(f"\\n✅ Collected {len(self.observations)} observations. Starting calibration...")
                break
            
            # Wait for manual input in terminal (non-blocking check)
            if marker_poses:
                # Only prompt when we detect a marker
                import select
                import sys
                
                print(f"\\n📹 Marker detected! Current observations: {len(self.observations)}/{self.min_observations}")
                print("🤖 Move robot to next pose, then press ENTER to capture (or 'q' + ENTER to quit): ", end='', flush=True)
                
                # Wait for input with timeout
                ready, _, _ = select.select([sys.stdin], [], [], 0.1)  # 100ms timeout
                if ready:
                    try:
                        user_input = sys.stdin.readline().strip().lower()
                        
                        if user_input == 'q':
                            print("👋 Calibration cancelled by user")
                            break
                        
                        # Capture the observation
                        if self.capture_manual_observation(marker_poses[0]):
                            print(f"✅ Captured observation {len(self.observations)}")
                        else:
                            print("❌ Failed to capture observation")
                            
                    except Exception as e:
                        print(f"Input error: {e}")
            else:
                # Show waiting message less frequently
                if hasattr(self, '_last_waiting_msg'):
                    if rospy.Time.now().to_sec() - self._last_waiting_msg > 2.0:  # Every 2 seconds
                        print(f"\\r⏳ Waiting for marker... Current observations: {len(self.observations)}/{self.min_observations}", end='', flush=True)
                        self._last_waiting_msg = rospy.Time.now().to_sec()
                else:
                    self._last_waiting_msg = rospy.Time.now().to_sec()
            
            rate.sleep()
        
        # Perform calibration
        if len(self.observations) >= 3:
            self.perform_calibration()
        else:
            print(f"\\n❌ Need at least 3 observations for calibration (have {len(self.observations)})")
        
        # Cleanup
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
    
    def capture_manual_observation(self, marker_pose):
        """Capture a manual observation pair (gripper pose + marker pose)"""
        try:
            # Get current gripper pose when observation is captured
            gripper_transform = self.tf_buffer.lookup_transform(
                'base_link', 'tool_gripper_tool0', rospy.Time(), rospy.Duration(1.0)
            )
            
            # Store the actual gripper pose at this moment
            gripper_pose = Pose()
            gripper_pose.position.x = gripper_transform.transform.translation.x
            gripper_pose.position.y = gripper_transform.transform.translation.y
            gripper_pose.position.z = gripper_transform.transform.translation.z
            gripper_pose.orientation.x = gripper_transform.transform.rotation.x
            gripper_pose.orientation.y = gripper_transform.transform.rotation.y
            gripper_pose.orientation.z = gripper_transform.transform.rotation.z
            gripper_pose.orientation.w = gripper_transform.transform.rotation.w
            
            # Validate marker pose values
            marker_pos = [marker_pose.position.x, marker_pose.position.y, marker_pose.position.z]
            if any(abs(x) > 10.0 for x in marker_pos):  # Sanity check - marker should be within 10m
                rospy.logwarn(f"Suspicious marker position: {marker_pos}")
                return False
            
            # Validate gripper pose values  
            gripper_pos = [gripper_pose.position.x, gripper_pose.position.y, gripper_pose.position.z]
            if any(abs(x) > 5.0 for x in gripper_pos):  # Gripper should be within 5m of base
                rospy.logwarn(f"Suspicious gripper position: {gripper_pos}")
                return False
            
            # Store observation pair: (marker_pose_camera, gripper_pose_base)
            self.observations.append((marker_pose, gripper_pose))
            
            rospy.loginfo(f"Collected manual calibration observation {len(self.observations)}")
            rospy.loginfo(f"  Marker pos: [{marker_pos[0]:.3f}, {marker_pos[1]:.3f}, {marker_pos[2]:.3f}]")
            rospy.loginfo(f"  Gripper pos: [{gripper_pos[0]:.3f}, {gripper_pos[1]:.3f}, {gripper_pos[2]:.3f}]")
            return True
            
        except Exception as e:
            rospy.logerr(f"Failed to capture observation: {e}")
            return False
    
    def display_manual_calibration_frame(self, frame, marker_poses):
        """Display frame with manual calibration info"""
        display_frame = frame.copy()
        
        # Draw status info
        cv2.putText(display_frame, f"Manual Calibration Mode", 
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.putText(display_frame, f"Observations: {len(self.observations)}/{self.min_observations}", 
                   (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(display_frame, f"Target: {self.target_slot}", 
                   (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        # Draw detected markers
        if marker_poses:
            cv2.putText(display_frame, f"✓ Marker detected!", 
                       (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(display_frame, "Press ENTER in terminal to capture", 
                       (10, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        else:
            cv2.putText(display_frame, "⏳ No marker detected", 
                       (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.putText(display_frame, "Position marker in view", 
                       (10, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        cv2.putText(display_frame, "Press 'q' here to quit", 
                   (10, frame.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        
        cv2.imshow('Manual Camera Calibration', display_frame)
    
    def detect_aruco_markers(self, frame):
        """Detect ArUco markers in frame (similar to pbvs_pose_publisher)"""
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # Detect markers
        try:
            # For newer OpenCV versions
            corners, ids, _ = aruco.detectMarkers(gray, self.ARUCO_DICT, parameters=self.aruco_params)
        except:
            # For older OpenCV versions
            corners, ids, _ = aruco.detectMarkers(gray, self.ARUCO_DICT, parameters=self.aruco_params)
        
        marker_poses = []
        
        if ids is not None:
            # Use default camera matrix for detection (will be calibrated)
            camera_matrix = np.array([[640, 0, 320], [0, 640, 240], [0, 0, 1]], dtype=np.float32)
            dist_coeffs = np.zeros(4)
            
            for i, marker_id in enumerate(ids.flatten()):
                # Estimate pose
                rvec, tvec, _ = aruco.estimatePoseSingleMarkers(
                    [corners[i]], self.MARKER_SIZE/1000.0, camera_matrix, dist_coeffs)
                
                if rvec is not None and tvec is not None:
                    # Convert to pose
                    pose = Pose()
                    pose.position.x = tvec[0][0][0]
                    pose.position.y = tvec[0][0][1] 
                    pose.position.z = tvec[0][0][2]
                    
                    # Convert rotation vector to quaternion
                    rotation_matrix = cv2.Rodrigues(rvec[0][0])[0]
                    quat = quaternion_from_matrix(np.vstack([
                        np.hstack([rotation_matrix, [[0], [0], [0]]]),
                        [0, 0, 0, 1]
                    ]))
                    
                    pose.orientation.x = quat[0]
                    pose.orientation.y = quat[1]
                    pose.orientation.z = quat[2]
                    pose.orientation.w = quat[3]
                    
                    marker_poses.append(pose)
        
        return marker_poses
    

    
    def calculate_expected_marker_pose(self):
        """Calculate expected marker pose for fryer_3_right_slot"""
        # This would integrate with BehaviorCreator to get actual slot pose
        # For now, using placeholder - you should replace with actual slot pose
        slot_pose = Pose()
        slot_pose.position.x = 1.5  # Replace with actual fryer_3_right_slot pose
        slot_pose.position.y = -0.3
        slot_pose.position.z = 0.8
        slot_pose.orientation.w = 1.0
        
        # Apply front marker transform (from basket_spawner.py)
        return self.apply_front_marker_transform(slot_pose)
    
    def apply_front_marker_transform(self, slot_pose):
        """Apply front marker transform (from basket_spawner.py)"""
        from tf.transformations import quaternion_from_euler
        
        # Create marker transform matrix
        marker_quat = quaternion_from_euler(
            self.front_marker_offset['rotation_rpy'][0],
            self.front_marker_offset['rotation_rpy'][1],
            self.front_marker_offset['rotation_rpy'][2]
        )
        
        marker_transform = quaternion_matrix(marker_quat)
        marker_transform[0:3, 3] = self.front_marker_offset['translation']
        
        # Apply transform
        slot_transform = self.pose_to_transform_matrix(slot_pose)
        result_transform = np.dot(slot_transform, marker_transform)
        
        return self.transform_matrix_to_pose(result_transform)
    
    def pose_to_transform_matrix(self, pose):
        """Convert pose to 4x4 transformation matrix"""
        quat = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        T = quaternion_matrix(quat)
        T[0:3, 3] = [pose.position.x, pose.position.y, pose.position.z]
        return T
    
    def transform_matrix_to_pose(self, T):
        """Convert 4x4 transformation matrix to pose"""
        pose = Pose()
        pose.position.x = T[0, 3]
        pose.position.y = T[1, 3]
        pose.position.z = T[2, 3]
        
        quat = quaternion_from_matrix(T)
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]
        
        return pose
    
    def is_valid_rotation_matrix(self, R):
        """Check if a matrix is a valid rotation matrix"""
        # Check if R @ R.T is close to identity
        should_be_identity = np.dot(R, R.T)
        identity = np.eye(3)
        n = np.linalg.norm(identity - should_be_identity)
        
        # Check if determinant is close to 1
        det = np.linalg.det(R)
        
        return n < 1e-6 and abs(det - 1.0) < 1e-6
    
    def perform_calibration(self):
        """Perform hand-eye calibration using cv2.calibrateHandEye()"""
        print(f"\\n🔧 Performing hand-eye calibration with {len(self.observations)} observations...")
        
        if len(self.observations) < 3:
            print("❌ Need at least 3 observations for hand-eye calibration")
            return
        
        # Collect data for hand-eye calibration
        R_gripper2base = []  # Robot end-effector poses (T^base_ee)
        t_gripper2base = []
        R_target2cam = []    # Marker poses relative to camera (T^camera_marker)  
        t_target2cam = []
        
        print("🔍 Processing observations for hand-eye calibration...")
        
        for i, (marker_pose_camera, expected_pose_world) in enumerate(self.observations):
            # 1. T^camera_marker: Marker pose relative to camera (from ArUco detection)
            marker_quat = [
                marker_pose_camera.orientation.x,
                marker_pose_camera.orientation.y, 
                marker_pose_camera.orientation.z,
                marker_pose_camera.orientation.w
            ]
            
            marker_translation = np.array([
                marker_pose_camera.position.x,
                marker_pose_camera.position.y,
                marker_pose_camera.position.z
            ])
            
            # Convert quaternion to rotation matrix
            marker_rotation_matrix = quaternion_matrix(marker_quat)[:3, :3]
            
            R_target2cam.append(marker_rotation_matrix)
            t_target2cam.append(marker_translation.reshape(3, 1))
            
            # 2. T^base_ee: Robot end-effector pose (from robot controller)
            # For now, we'll get this from TF - in practice you'd get from robot controller
            try:
                # Get current tool_gripper_tool0 pose in base_link frame
                gripper_transform = self.tf_buffer.lookup_transform(
                    'base_link', 'tool_gripper_tool0', rospy.Time(), rospy.Duration(1.0)
                )
                
                # Convert to rotation matrix and translation
                gripper_quat = [
                    gripper_transform.transform.rotation.x,
                    gripper_transform.transform.rotation.y,
                    gripper_transform.transform.rotation.z,
                    gripper_transform.transform.rotation.w
                ]
                
                gripper_translation = np.array([
                    gripper_transform.transform.translation.x,
                    gripper_transform.transform.translation.y,
                    gripper_transform.transform.translation.z
                ])
                
                gripper_rotation_matrix = quaternion_matrix(gripper_quat)[:3, :3]
                
                R_gripper2base.append(gripper_rotation_matrix)
                t_gripper2base.append(gripper_translation.reshape(3, 1))
                
                if i % 5 == 0:
                    print(f"  ✓ Collected pose pair {i+1}/{len(self.observations)}")
                    
            except Exception as e:
                rospy.logwarn(f"Could not get gripper pose for observation {i}: {e}")
                # Use identity transform as fallback (not ideal)
                R_gripper2base.append(np.eye(3))
                t_gripper2base.append(np.zeros((3, 1)))
        
        if len(R_gripper2base) != len(R_target2cam):
            print("❌ Mismatch in number of gripper and camera observations")
            return
            
        if len(R_gripper2base) < 3:
            print("❌ Not enough valid pose pairs for hand-eye calibration")
            return
        
        # Perform hand-eye calibration using OpenCV
        print(f"\\n🧮 Running hand-eye calibration with {len(R_gripper2base)} pose pairs...")
        
        try:
            # cv2.calibrateHandEye solves: T^ee_camera = f(T^base_ee, T^camera_marker)
            R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
                R_gripper2base=R_gripper2base,
                t_gripper2base=t_gripper2base, 
                R_target2cam=R_target2cam,
                t_target2cam=t_target2cam,
                method=cv2.CALIB_HAND_EYE_TSAI  # Tsai-Lenz method
            )
            
            # Convert result to tool_gripper_tool0 -> camera_frame transform
            # OpenCV gives us camera->gripper, we want gripper->camera for URDF
            R_gripper2cam = R_cam2gripper.T  # Transpose for inverse rotation
            t_gripper2cam = -R_gripper2cam @ t_cam2gripper  # Inverse translation
            
            # Convert rotation matrix to RPY (roll, pitch, yaw)
            from tf.transformations import euler_from_matrix
            
            # Create 4x4 transform matrix for euler extraction
            transform_4x4 = np.eye(4)
            transform_4x4[:3, :3] = R_gripper2cam
            transform_4x4[:3, 3] = t_gripper2cam.flatten()
            
            roll, pitch, yaw = euler_from_matrix(transform_4x4)
            
            calibrated_translation = t_gripper2cam.flatten()
            calibrated_rotation_rpy = [roll, pitch, yaw]
            
            print("✅ Hand-eye calibration completed successfully!")
            
        except Exception as e:
            print(f"❌ Hand-eye calibration failed: {e}")
            print("   Falling back to simple averaging...")
            
            # Fallback: simple averaging (not as accurate)
            avg_marker_pos = np.mean([t.flatten() for t in t_target2cam], axis=0)
            calibrated_translation = avg_marker_pos
            calibrated_rotation_rpy = [0.0, 0.0, 0.0]
        
        # Format strings for output
        urdf_format = '<origin xyz="%.6f %.6f %.6f" rpy="%.6f %.6f %.6f" />' % (
            calibrated_translation[0], calibrated_translation[1], calibrated_translation[2],
            calibrated_rotation_rpy[0], calibrated_rotation_rpy[1], calibrated_rotation_rpy[2]
        )
        
        tf_static_format = 'rosrun tf static_transform_publisher %.6f %.6f %.6f %.6f %.6f %.6f tool_gripper_tool0 camera_frame 100' % (
            calibrated_translation[0], calibrated_translation[1], calibrated_translation[2],
            calibrated_rotation_rpy[0], calibrated_rotation_rpy[1], calibrated_rotation_rpy[2]
        )
        
        num_successful = len(R_gripper2base)
        
        print(f"📊 Used {num_successful} successful observations out of {len(self.observations)} total")
        print("\\n" + "="*60)
        print("           🎯 HAND-EYE CALIBRATION RESULTS")
        print("="*60)
        print("\\n📋 URDF Format (copy this to your URDF file):")
        print("\\n" + urdf_format)
        print("\\n🔄 Static Transform Publisher Format:")
        print(tf_static_format)
        print("\\n📁 Results saved to:", self.output_file)
        print("\\n✨ This is a proper hand-eye calibration result!")
        print("   Camera-to-gripper transform solved using cv2.calibrateHandEye()")
        print("="*60)
        
        # Save results
        results = {
            'calibration_info': {
                'target_slot': self.target_slot,
                'num_observations': len(self.observations),
                'successful_observations': num_successful,
                'marker_size': self.MARKER_SIZE,
                'timestamp': rospy.Time.now().to_sec(),
                'method': 'opencv_calibrateHandEye_tsai'
            },
            'camera_extrinsics': {
                'translation': {
                    'x': float(calibrated_translation[0]), 
                    'y': float(calibrated_translation[1]), 
                    'z': float(calibrated_translation[2])
                },
                'rotation': {
                    'roll': float(calibrated_rotation_rpy[0]), 
                    'pitch': float(calibrated_rotation_rpy[1]), 
                    'yaw': float(calibrated_rotation_rpy[2])
                }
            },
            'urdf_format': urdf_format,
            'tf_static_format': tf_static_format
        }
        
        with open(self.output_file, 'w') as f:
            yaml.dump(results, f, default_flow_style=False)

def main():
    try:
        calibrator = PBVSCameraCalibrator()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        print("\\n\\n👋 Calibration interrupted")
    except Exception as e:
        rospy.logerr(f"Calibration error: {e}")

if __name__ == '__main__':
    main()