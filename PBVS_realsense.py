import cv2
import cv2.aruco as aruco
import numpy as np
import rotm2euler
import matplotlib.pyplot as plt
import math
import os
import time
import GUI
import aruco_axis
import argparse

try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False
    print("[WARNING]: pyrealsense2 not available. Install with: pip install pyrealsense2")

# Command line arguments
parser = argparse.ArgumentParser(description='Implements the Position-Based Visual Servo with RealSense depth camera.')
parser.add_argument('-sc', '--show_charts', action='store_true',
    help='Shows the charts of position and orientation in real time')
parser.add_argument('-sg', '--show_gui', action='store_true', default=False,
    help='Shows the gui to reach the desired pose of the ArUco marker')
parser.add_argument('-rs', '--use_realsense', action='store_true', default=False,
    help='Use RealSense depth camera for enhanced 3D position detection')
parser.add_argument('-d', '--depth_only', action='store_true', default=False,
    help='Use depth information only for position estimation (requires --use_realsense)')
args = parser.parse_args()

MARKER_SIZE = 21.5 # millimeters
RED = (0, 0, 255)
GREEN = (0, 255, 0)
BLUE = (255, 0, 0)

class RealSenseCamera:
    def __init__(self, width=640, height=480, fps=30):
        """Initialize RealSense camera pipeline"""
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Configure streams
        self.config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        
        # Start pipeline with timeout handling
        try:
            print("[INFO]: Starting RealSense pipeline...")
            self.profile = self.pipeline.start(self.config)
            
            # Wait for a few frames to stabilize with longer timeout
            print("[INFO]: Waiting for camera to stabilize...")
            for i in range(10):  # Try more attempts
                try:
                    frames = self.pipeline.wait_for_frames(timeout_ms=5000)  # Longer timeout
                    if frames:
                        print(f"[INFO]: Got frames on attempt {i+1}")
                        break
                    else:
                        print(f"[WARNING]: No frames on attempt {i+1}")
                except Exception as e:
                    print(f"[WARNING]: Attempt {i+1} failed: {e}")
                    if i == 9:  # Last attempt
                        raise RuntimeError("Failed to get frames after 10 attempts")
            
        except Exception as e:
            print(f"[ERROR]: Failed to start RealSense pipeline: {e}")
            # Try to stop pipeline if it was started
            try:
                self.pipeline.stop()
            except:
                pass
            raise
        
        # Get depth scale (units of depth camera)
        depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()
        
        # Get camera intrinsics
        color_stream = self.profile.get_stream(rs.stream.color)
        self.color_intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
        
        depth_stream = self.profile.get_stream(rs.stream.depth)  
        self.depth_intrinsics = depth_stream.as_video_stream_profile().get_intrinsics()
        
        # Create align object to align depth to color
        self.align = rs.align(rs.stream.color)
        
        print(f"[INFO]: RealSense initialized. Depth scale: {self.depth_scale}")
        print(f"[INFO]: Color intrinsics: {self.color_intrinsics}")
        
    def get_frames(self, timeout_ms=1000):
        """Get aligned color and depth frames"""
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=timeout_ms)
            aligned_frames = self.align.process(frames)
            
            color_frame = aligned_frames.get_color_frame()
            depth_frame = aligned_frames.get_depth_frame()
            
            if not color_frame or not depth_frame:
                return None, None
                
            # Convert to numpy arrays
            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())
            
            return color_image, depth_image
        except Exception as e:
            print(f"[WARNING]: Failed to get frames: {e}")
            return None, None
    
    def get_3d_point(self, pixel_x, pixel_y, depth_image):
        """Convert 2D pixel coordinates to 3D world coordinates using depth"""
        depth_value = depth_image[pixel_y, pixel_x] * self.depth_scale
        
        if depth_value == 0:
            return None
            
        # Convert pixel to 3D point using camera intrinsics
        point_3d = rs.rs2_deproject_pixel_to_point(
            self.color_intrinsics, [pixel_x, pixel_y], depth_value)
        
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

def get_marker_3d_position_from_depth(corners, depth_image, rs_camera):
    """
    Get 3D position of marker center using depth information
    
    Args:
        corners: ArUco marker corners in image coordinates
        depth_image: Depth image from RealSense
        rs_camera: RealSense camera object
        
    Returns:
        3D position of marker center in camera coordinate system
    """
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

def enhance_pose_with_depth(rvec, tvec, corners, depth_image, rs_camera, marker_size):
    """
    Enhance pose estimation by incorporating depth information
    
    Args:
        rvec, tvec: Initial pose estimation from solvePnP
        corners: ArUco marker corners
        depth_image: Depth image
        rs_camera: RealSense camera object
        marker_size: Size of ArUco marker in mm
        
    Returns:
        Enhanced tvec with depth information
    """
    # Get 3D position from depth
    depth_position = get_marker_3d_position_from_depth(corners, depth_image, rs_camera)
    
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
    if args.use_realsense and not REALSENSE_AVAILABLE:
        print("[ERROR]: RealSense requested but pyrealsense2 not available.")
        print("Install with: pip install pyrealsense2")
        return
    
    # Initialize camera
    if args.use_realsense:
        print("[INFO]: Using RealSense depth camera")
        try:
            rs_camera = RealSenseCamera()
            K, dist = rs_camera.get_camera_matrix()
            cap = None
        except Exception as e:
            print(f"[ERROR]: Failed to initialize RealSense camera: {e}")
            print("[INFO]: Falling back to standard camera")
            rs_camera = None
            args.use_realsense = False  # Disable RealSense mode
    
    if not args.use_realsense:
        print("[INFO]: Using standard camera")
        rs_camera = None
        # Read intrinsic parameters of the camera
        try:
            with np.load('bin/camera_matrix.npz') as X:
                K, dist, rvecs, tvecs = [X[i] for i in ('camera_matrix', 'dist', 'rvecs', 'tvecs')]
        except FileNotFoundError:
            print("[ERROR]: Camera calibration file not found. Please calibrate camera first.")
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
                        print(f"Using camera index: {camera_index}")
                        print(f"Frame shape: {test_frame.shape}")
                        break
                    test_cap.release()
            except Exception as e:
                print(f"Error testing camera {camera_index}: {e}")
                if 'test_cap' in locals():
                    test_cap.release()
        
        if cap is None:
            print("Error: No suitable camera found. Please check camera connection.")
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
        print("[INFO]: Using older OpenCV ArUco API")

    # Define coordinates in object coordinate space (3D space)
    obj_points = np.zeros((5, 3), np.float32)
    obj_points[1, 0], obj_points[1, 1], obj_points[2, 0] = -MARKER_SIZE/2, -MARKER_SIZE/2, MARKER_SIZE/2
    obj_points[2, 1], obj_points[3, 0], obj_points[3, 1] = -MARKER_SIZE/2, MARKER_SIZE/2, MARKER_SIZE/2
    obj_points[4, 0], obj_points[4, 1] = -MARKER_SIZE/2, MARKER_SIZE/2

    # 3D axis coordinates to be drawn on the ArUco marker 
    axis = np.float32([[45, 0, 0], [0, -45, 0], [0, 0, -45]]).reshape(-1, 3)

    estimated_pose = np.identity(n=4, dtype=np.float64) # Estimated pose matrix
    desired_pose = np.identity(n=4, dtype=np.float64) # Desired pose matrix

    # Lists that will store pose info to plot it afterwards
    roll_list, pitch_list, yaw_list = [], [], []
    x_list, y_list, z_list = [], [], []
    x_e_list, y_e_list, z_e_list = [], [], []
    roll_e_list, pitch_e_list, yaw_e_list = [], [], []
    time_list = []
    
    # Initialize variables to avoid reference before assignment
    realworld_tvec = np.array([0.0, 0.0, 0.0])
    estimated_euler_angles = np.array([0.0, 0.0, 0.0])
    desired_realworld_tvec = np.array([0.0, 0.0, 0.0])
    desired_euler_angles = np.array([0.0, 0.0, 0.0])
    roll, pitch, yaw = 0.0, 0.0, 0.0

    if args.show_charts:
        figure1, ax1 = plt.subplots(nrows=2, ncols=1, figsize=(7, 5))
        figure2, ax2 = plt.subplots(nrows=2, ncols=1, figsize=(7, 5))
        start_time = time.time()

    if args.show_gui:
        # Set up the GUI window to display the info
        root = 'PBVS - info'
        cv2.namedWindow(root)
        img_info = np.ones((600, 700, 3), np.uint8)

    try:
        while True:
            # Read frames
            if args.use_realsense:
                frame, depth_image = rs_camera.get_frames(timeout_ms=2000)
                if frame is None or depth_image is None:
                    print("Warning: Failed to read frames from RealSense, skipping...")
                    continue
                ret = True
            else:
                ret, frame = cap.read()
                depth_image = None
                
            # Check if frame was read successfully
            if not ret or frame is None:
                print("Error: Failed to read frame from camera")
                break

            if args.show_gui:
                cv2.namedWindow(root)
                img_info = np.ones((600, 700, 3), np.uint8)

            # Convert image to gray scale
            frame_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

            try:
                if use_new_api:
                    corners, ids, rejected = aruco_detector.detectMarkers(frame_gray)
                else:
                    corners, ids, rejected = aruco.detectMarkers(frame_gray, ARUCO_DICT, parameters=detector_params)
            except Exception as e:
                print(f"Error in ArUco detection: {e}")
                continue
            
            # Verify at least one ArUco marker was detected
            if len(corners) > 0 and ids is not None:
                try:
                    desired_pose = np.load('bin/desired_pose.npy')
                    desired_realworld_tvec = np.load('bin/desired_realworld_tvec.npy')
                    desired_euler_angles = np.load('bin/desired_euler_angles.npy')
                except FileNotFoundError:
                    print('[INFO]: FileNotFoundError handled, check if all .npy files were loaded')
                    # Use default values if files don't exist
                    desired_realworld_tvec = np.array([0.0, 0.0, 100.0])  # 100mm away as default
                    desired_euler_angles = np.array([0.0, 0.0, 0.0])

                aruco.drawDetectedMarkers(frame, corners)

                # Process the first detected marker
                marker_corners = corners[0][0]  # Get the 4 corners of the first marker
                
                # Center point between the 4 corners
                aruco_center = np.asarray((
                    int((marker_corners[0][0] + marker_corners[2][0]) / 2),
                    int((marker_corners[0][1] + marker_corners[2][1]) / 2)
                ))
                
                # Create object points for the marker (center + 4 corners)
                marker_obj_points = np.array([
                    [0, 0, 0],  # Center
                    [-MARKER_SIZE/2, -MARKER_SIZE/2, 0],  # Top-left
                    [MARKER_SIZE/2, -MARKER_SIZE/2, 0],   # Top-right  
                    [MARKER_SIZE/2, MARKER_SIZE/2, 0],    # Bottom-right
                    [-MARKER_SIZE/2, MARKER_SIZE/2, 0]    # Bottom-left
                ], dtype=np.float32)
                
                # Create image points (center + 4 corners)
                marker_img_points = np.array([
                    aruco_center,
                    marker_corners[0],  # Top-left
                    marker_corners[1],  # Top-right
                    marker_corners[2],  # Bottom-right  
                    marker_corners[3]   # Bottom-left
                ], dtype=np.float32).reshape(-1, 1, 2)

                # Draw axis and corners of the markers
                marker_pose_found = False
                try:
                    if args.use_realsense and args.depth_only:
                        # Use depth-only position estimation
                        depth_position = get_marker_3d_position_from_depth(
                            [corners[0]], depth_image, rs_camera)
                        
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
                            print("[INFO]: Could not get depth position")
                    else:
                        # Standard solvePnP approach
                        # Use only the 4 corner points, not center + corners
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
                            print("[INFO]: solvePnP failed")
                            continue
                        
                        # Enhance with depth information if available
                        if args.use_realsense and depth_image is not None:
                            tvec = enhance_pose_with_depth(
                                rvec, tvec, [corners[0]], depth_image, rs_camera, MARKER_SIZE)
                        
                        # Draw corner points and coordinates
                        for i, corner in enumerate(marker_corners):
                            corner_x, corner_y = int(corner[0]), int(corner[1])
                            center_coordinates = (corner_x, corner_y)
                            
                            cv2.circle(frame, center_coordinates, 3, BLUE, -1)
                            corner_xy_str = '({0}, {1})'.format(corner_x, corner_y)
                            cv2.putText(frame, corner_xy_str, center_coordinates, cv2.FONT_HERSHEY_PLAIN,
                                0.8, RED, 1, cv2.LINE_AA)
                        
                        # Draw center point
                        cv2.circle(frame, tuple(aruco_center), 5, GREEN, -1)

                        # Draw 3D axis
                        img_pts, _ = cv2.projectPoints(axis, rvec, tvec, K, dist)
                        # Use the center point as the starting point for the axis
                        center_point_for_axis = aruco_center.reshape(1, -1)
                        aruco_axis.draw_axis(frame, center_point_for_axis, img_pts)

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
                    print(f'[INFO]: Error in pose estimation: {e}')
                    continue
                
                # Only process if we found a valid marker pose
                if marker_pose_found:
                    estimated_euler_angles = np.array([roll, pitch, yaw])

                    # Construct homogeneous transformation matrix
                    estimated_pose[:3, :3] = R
                    estimated_pose[:3, 3] = realworld_tvec
                    
                    # Add depth information to display
                    if args.use_realsense and depth_image is not None:
                        depth_at_center = depth_image[aruco_center[1], aruco_center[0]] * rs_camera.depth_scale
                        depth_text = f"Depth: {depth_at_center:.3f}m"
                        cv2.putText(frame, depth_text, (aruco_center[0], aruco_center[1] - 20), 
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, GREEN, 2)

                    if args.show_gui:
                        GUI.display_info_on_screen(img=frame, tvec=realworld_tvec, euler=estimated_euler_angles,
                            tvec_d=desired_realworld_tvec, euler_d=desired_euler_angles)

                    # Store pose, and pose error values to plot them
                    x_list.append(realworld_tvec[0])
                    y_list.append(realworld_tvec[1])
                    z_list.append(realworld_tvec[2])

                    roll_list.append(roll)
                    pitch_list.append(pitch)
                    yaw_list.append(yaw)

                    x_e_list.append(realworld_tvec[0] - desired_realworld_tvec[0]) 
                    y_e_list.append(realworld_tvec[1] - desired_realworld_tvec[1]) 
                    z_e_list.append(realworld_tvec[2] - desired_realworld_tvec[2]) 

                    roll_e_list.append(roll - desired_euler_angles[0])
                    pitch_e_list.append(pitch - desired_euler_angles[1])
                    yaw_e_list.append(yaw - desired_euler_angles[2])

            if args.show_charts and len(x_list) > 0:
                current_time = time.time() - start_time
                time_list.append(current_time)
                GUI.display_pose_graphs(time=time_list, current_time=current_time, x=x_list, y=y_list,
                    z=z_list, R= roll_list, P=pitch_list, Y=yaw_list, axis=ax1)

                GUI.display_error_graphs(time=time_list, current_time=current_time, x_e=x_e_list,
                    y_e=y_e_list, z_e=z_e_list, R_e= roll_e_list, P_e=pitch_e_list, Y_e=yaw_e_list,
                    axis=ax2)

            plt.pause(0.001) # To constantly refresh the graph

            if args.show_gui and len(x_list) > 0:
                GUI.display_translation_info(img=img_info, tvec=realworld_tvec,
                    tvec_d=desired_realworld_tvec)
                GUI.display_rotation_info(img=img_info, euler=estimated_euler_angles,
                    euler_d=desired_euler_angles)
                GUI.display_interpretation(img=img_info, tvec=realworld_tvec, euler=estimated_euler_angles,
                    tvec_d=desired_realworld_tvec, euler_d=desired_euler_angles)
        
            if args.show_gui:
                GUI.display_background(img_info)
                cv2.imshow(root, img_info)
            
            # Show depth image if available
            if args.use_realsense and depth_image is not None:
                # Create colorized depth image for visualization
                depth_colormap = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)
                cv2.imshow('PBVS - Depth', depth_colormap)
            
            cv2.imshow('PBVS - RGB', frame)

            # If 'q' pressed, save the current pose of the ArUco marker 
            if cv2.waitKey(1) & 0xFF == ord('q') and len(x_list) > 0:
                desired_pose = estimated_pose
                desired_euler_angles = estimated_euler_angles
                desired_realworld_tvec = realworld_tvec

                np.save('bin/desired_pose.npy', desired_pose)
                np.save('bin/desired_euler_angles.npy', desired_euler_angles)
                np.save('bin/desired_realworld_tvec.npy', desired_realworld_tvec)

                print('[INFO]: ArUco marker pose saved')

            # If ESC pressed exit
            if cv2.waitKey(1) & 0xFF == 27:
                break

    except KeyboardInterrupt:
        print("\n[INFO]: Interrupted by user")
    except Exception as e:
        print(f"[ERROR]: {e}")
    finally:
        # Close all 
        if cap is not None:
            cap.release()
        if rs_camera is not None:
            rs_camera.release()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()