import cv2
import cv2.aruco as aruco
import numpy as np
import rotm2euler
import matplotlib
matplotlib.use('Agg')  # Use non-interactive backend
import matplotlib.pyplot as plt
import math
import os
import time
import GUI
import aruco_axis
import argparse

# Command line arguments
parser = argparse.ArgumentParser(description='Implements the Position-Based Visual Servo.')
# parser.add_argument('-sc', '--show_charts', type=bool, action=argparse.BooleanOptionalAction,
# 	metavar='', required=False, help='Shows the charts of position and orientationin real time')
# parser.add_argument('--show_charts', dest='show_charts', action='store_true', help="Show charts")
# parser.add_argument('--no-show_charts', dest='show_charts', action='store_false', help="Do not show charts")
# parser.set_defaults(show_charts=False)
# parser.add_argument('-sg', '--show_gui', default=True, type=bool, 
# 	action=argparse.BooleanOptionalAction, metavar='', required=False,
# 	help='Shows the gui to reach the desired pose of the ArUco marker')
# args = parser.parse_args()

parser.add_argument(
    '--show_gui', dest='show_gui', action='store_true',
    help='Shows the GUI to reach the desired pose of the ArUco marker'
)
parser.add_argument(
    '--no-show_gui', dest='show_gui', action='store_false',
    help='Disables the GUI'
)
parser.set_defaults(show_gui=True)
parser.add_argument('--show_charts', dest='show_charts', action='store_true', help='Show charts')
parser.add_argument('--no-show_charts', dest='show_charts', action='store_false', help='Do not show charts')
parser.set_defaults(show_charts=False)

args = parser.parse_args()
print(args.show_charts)

MARKER_SIZE = 21.5 # milimeters - adjusted for accuracy
RED = (0, 0, 255)
GREEN = (0, 255, 0)
BLUE = (255, 0, 0)

def main():
	global MARKER_SIZE
	
	# Read intrinsic parameters of the camera
	with np.load('bin/camera_matrix.npz') as X:
		K = X['camera_matrix']
		dist = X['dist']
		# rvecs and tvecs are not needed for pose estimation - they're calibration-specific
		# We'll calculate pose vectors for each detected marker instead
		
		# Check if calibration file contains marker size information
		if 'marker_length_mm' in X:
			MARKER_SIZE = float(X['marker_length_mm'])
			print(f"Using marker size from calibration: {MARKER_SIZE:.2f}mm")
		else:
			print(f"No marker size in calibration file, using default: {MARKER_SIZE:.2f}mm")

	# Define the 4X4 bit ArUco tag
	ARUCO_DICT = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
	
	# Create ArUco detector with default parameters
	# Handle different OpenCV versions
	try:
		# For newer OpenCV versions (4.7+)
		aruco_detector = aruco.ArucoDetector(ARUCO_DICT)
	except AttributeError:
		try:
			# For OpenCV 4.5-4.6
			aruco_params = aruco.DetectorParameters_create()
			aruco_detector = aruco.ArucoDetector(ARUCO_DICT, aruco_params)
		except AttributeError:
			# For older OpenCV versions
			aruco_params = aruco.DetectorParameters_create()
			# Will use detectMarkers directly with dictionary and parameters

	# Define camera to use and set resolution and frame rate
	# Scan for available cameras and let user select
	print("[INFO]: Scanning for available cameras...")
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
				print(f"[INFO]: Found working camera at /dev/video{i} ({width}x{height} @ {fps}fps)")
			test_cap.release()
	
	if not available_cameras:
		print("[ERROR]: No working cameras found!")
		return
	
	# Display available cameras and let user choose
	print("\n[CAMERA SELECTION]")
	print("Available cameras:")
	for i, cam in enumerate(available_cameras):
		print(f"  {i+1}. {cam['device']} - {cam['resolution']} @ {cam['fps']}fps")
	
	while True:
		try:
			choice = input(f"\nSelect camera (1-{len(available_cameras)}) or 'q' to quit: ").strip()
			if choice.lower() == 'q':
				print("Exiting...")
				return
			
			choice_idx = int(choice) - 1
			if 0 <= choice_idx < len(available_cameras):
				selected_camera = available_cameras[choice_idx]
				camera_index = selected_camera['index']
				print(f"[INFO]: Selected camera {selected_camera['device']}")
				break
			else:
				print(f"[ERROR]: Please enter a number between 1 and {len(available_cameras)}")
		except ValueError:
			print("[ERROR]: Please enter a valid number or 'q' to quit")
	
	# Open the selected camera
	cap = cv2.VideoCapture(camera_index)
	if not cap.isOpened():
		print(f"[ERROR]: Could not open selected camera {selected_camera['device']}")
		return
	
	# Set video format - try YUYV first, then MJPG as fallback
	cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc('Y','U','Y','V'))
	# Set resolution
	cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
	cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

	# Define coordinates in object coordinate space (3D space)
	# Standard ArUco marker corners (4 points)
	half_size = MARKER_SIZE / 2
	obj_points = np.array([
		[-half_size, -half_size, 0],  # bottom-left
		[ half_size, -half_size, 0],  # bottom-right  
		[ half_size,  half_size, 0],  # top-right
		[-half_size,  half_size, 0]   # top-left
	], dtype=np.float32)

	# 3D axis coordinates to be drawn on the ArUco marker 
	axis = np.float32([[45, 0, 0], [0, -45, 0], [0, 0, -45]]).reshape(-1, 3)

	estimated_pose = np.identity(n=4, dtype=np.float64) # Estimated pose matrix
	desired_pose = np.identity(n=4, dtype=np.float64) # Desired pose matrix

	print(f"desired_pose: {desired_pose}")

	# Initialize variables to prevent segmentation faults
	realworld_tvec = np.array([0.0, 0.0, 0.0])
	estimated_euler_angles = np.array([0.0, 0.0, 0.0])
	desired_realworld_tvec = np.array([0.0, 0.0, 0.0])
	desired_euler_angles = np.array([0.0, 0.0, 0.0])
	roll, pitch, yaw = 0.0, 0.0, 0.0

	# Lists that will store pose info to plot it afterwards
	roll_list, pitch_list, yaw_list = [], [], []
	x_list, y_list, z_list = [], [], []
	x_e_list, y_e_list, z_e_list = [], [], []
	roll_e_list, pitch_e_list, yaw_e_list = [], [], []
	time_list = []

	if args.show_charts:
		try:
			figure1, ax1 = plt.subplots(nrows=2, ncols=1, figsize=(7, 5))
			figure2, ax2 = plt.subplots(nrows=2, ncols=1, figsize=(7, 5))
			start_time = time.time()
			plt.ion()  # Turn on interactive mode
		except Exception as e:
			print(f"[ERROR]: Failed to initialize plots: {e}")
			args.show_charts = False

	if args.show_gui:
		# Set up the GUI window to display the info
		root = 'PBVS - info'
		cv2.namedWindow(root)
		img_info = np.ones((600, 700, 3), np.uint8)

	while True:
		# Read frames of the camera
		ret, frame = cap.read()
		
		if not ret or frame is None:
			print("[ERROR]: Failed to read frame from camera")
			break

		if args.show_gui:
			cv2.namedWindow(root)
			img_info = np.ones((600, 700, 3), np.uint8)

		# Convert image to gray scale
		frame_gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

		# Detect ArUco markers - handle different OpenCV versions
		try:
			if 'aruco_detector' in locals():
				corners, ids, rejected = aruco_detector.detectMarkers(frame_gray)
			else:
				# Fallback for older OpenCV versions
				corners, ids, rejected = aruco.detectMarkers(frame_gray, ARUCO_DICT, parameters=aruco_params)
		except Exception as e:
			print(f"[ERROR]: ArUco detection failed: {e}")
			corners, ids, rejected = [], None, []
		
		# Verify at least one ArUco marker was detected
		if len(corners) > 0 and ids is not None:
			marker_detected = False
			try:
				desired_pose = np.load('bin/desired_pose.npy')
				desired_realworld_tvec = np.load('bin/desired_realworld_tvec.npy')
				desired_euler_angles = np.load('bin/desired_euler_angles.npy')
			except FileNotFoundError:
				print('[INFO]: FileNotFoundError handled, check if all .npy files were loaded')
				pass

			aruco.drawDetectedMarkers(frame, corners)

			# Process each detected marker
			for marker_idx in range(len(ids)):
				try:
					# Get corners for this specific marker
					marker_corners = corners[marker_idx][0]
					
					# Calculate center point for visualization
					aruco_center = np.mean(marker_corners, axis=0).astype(int)
					
					# Try the simplest possible approach - use basic arrays without any conversion
					try:
						# Convert to the most basic format possible
						object_points = np.array([
							[-MARKER_SIZE/2, -MARKER_SIZE/2, 0],
							[ MARKER_SIZE/2, -MARKER_SIZE/2, 0],
							[ MARKER_SIZE/2,  MARKER_SIZE/2, 0],
							[-MARKER_SIZE/2,  MARKER_SIZE/2, 0]
						], dtype='float32')
						
						image_points = np.array(marker_corners, dtype='float32')
						camera_matrix = np.array(K, dtype='float32')
						distortion_coeffs = np.array(dist, dtype='float32').flatten()
						
						# Use the most basic solvePnP call
						retval, rvec, tvec = cv2.solvePnP(
							object_points,
							image_points, 
							camera_matrix,
							distortion_coeffs
						)
						
						if not retval:
							print("solvePnP returned False")
							continue
							
						success = True
						
					except Exception as e:
						print(f"Basic solvePnP failed: {e}")
						continue

					# Draw corners and center
					for corner in range(4):
						corner_x, corner_y = image_points[corner]
						center_coordinates = (int(corner_x), int(corner_y))

						cv2.circle(frame, center_coordinates, 3, BLUE, -1)
						
						corner_xy_str = '({0:.0f}, {1:.0f})'.format(corner_x, corner_y)
						cv2.putText(frame, corner_xy_str, center_coordinates, cv2.FONT_HERSHEY_PLAIN,
							0.8, RED, 1, cv2.LINE_AA)
					
					# Draw center point
					cv2.circle(frame, tuple(aruco_center), 3, BLUE, -1)

					# Draw axis
					img_pts, jac = cv2.projectPoints(axis, rvec, tvec, camera_matrix, distortion_coeffs)
					aruco_axis.draw_axis(frame, image_points, img_pts)

					rvec_flipped = -rvec.ravel()
					tvec_flipped = -tvec.ravel()

					# Convert rvec to a rotation matrix, and then to a Euler angles
					R, jacobian = cv2.Rodrigues(rvec_flipped)
					
					# From image plane to world coordinates
					realworld_tvec = np.dot(R, tvec_flipped)
					realworld_tvec[1], realworld_tvec[2] = -realworld_tvec[1], -realworld_tvec[2]
					
					# Conversion euler angles in radians, and then to degrees
					pitch, roll, yaw =  rotm2euler.rotation_matrix_to_euler_angles(R)
					pitch, roll, yaw = math.degrees(pitch), math.degrees(roll), math.degrees(yaw)
					estimated_euler_angles = np.array([roll, pitch, yaw])

					# Construct homogeneous transformation matrix
					estimated_pose[:3, :3] = R
					estimated_pose[:3, 3] = realworld_tvec
					
					marker_detected = True
					
				except Exception as e:
					print(f'[INFO]: Exception handled for marker {marker_idx}: {e}')
					continue

			if args.show_gui and marker_detected:
				GUI.display_info_on_screen(img=frame, tvec=realworld_tvec, euler=estimated_euler_angles,
					tvec_d=desired_realworld_tvec, euler_d=desired_euler_angles)

			# Store pose, and pose error values to plot them only if marker was detected
			if marker_detected:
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

				if args.show_charts:
					try:
						current_time = time.time() - start_time
						time_list.append(current_time)
						GUI.display_pose_graphs(time=time_list, current_time=current_time, x=x_list, y=y_list,
							z=z_list, R= roll_list, P=pitch_list, Y=yaw_list, axis=ax1)

						GUI.display_error_graphs(time=time_list, current_time=current_time, x_e=x_e_list,
							y_e=y_e_list, z_e=z_e_list, R_e= roll_e_list, P_e=pitch_e_list, Y_e=yaw_e_list,
							axis=ax2)
						
						plt.pause(0.001) # To constantly refresh the graph
					except Exception as e:
						print(f"[ERROR]: Plotting error: {e}")
						args.show_charts = False

			if args.show_gui and marker_detected:
				GUI.display_translation_info(img=img_info, tvec=realworld_tvec,
					tvec_d=desired_realworld_tvec)
				GUI.display_rotation_info(img=img_info, euler=estimated_euler_angles,
			    	euler_d=desired_euler_angles)
				GUI.display_interpretation(img=img_info, tvec=realworld_tvec, euler=estimated_euler_angles,
					tvec_d=desired_realworld_tvec, euler_d=desired_euler_angles)
		
		if args.show_gui:
			GUI.display_background(img_info)
			cv2.imshow(root, img_info)
		
		cv2.imshow('PVBS - RGB', frame)

		# If 'q' pressed, save the current pose of the ArUco marker 
		if cv2.waitKey(1) & 0xFF == ord('q'):
			if 'estimated_pose' in locals() and 'estimated_euler_angles' in locals() and 'realworld_tvec' in locals():
				desired_pose = estimated_pose
				desired_euler_angles = estimated_euler_angles
				desired_realworld_tvec = realworld_tvec

				try:
					np.save('bin/desired_pose.npy', desired_pose)
					np.save('bin/desired_euler_angles.npy', desired_euler_angles)
					np.save('bin/desired_realworld_tvec.npy', desired_realworld_tvec)
					print('[INFO]: ArUco marker pose saved')
				except Exception as e:
					print(f'[ERROR]: Failed to save pose: {e}')
			else:
				print('[WARNING]: No marker detected yet, cannot save pose')

		# If ESC pressed exit
		if cv2.waitKey(1) & 0xFF == 27:
			break

	# Close all 
	cap.release()
	cv2.destroyAllWindows()

if __name__ == '__main__':
	main()