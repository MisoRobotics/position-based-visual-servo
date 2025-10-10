#!/usr/bin/env python3

import numpy as np
import cv2
import cv2.aruco as aruco
import math
import sys
import os

# Add the current directory to path for imports
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
import rotm2euler

def test_pose_calculation():
    """Test the pose calculation with known marker positions"""
    
    print("="*60)
    print("ARUCO POSE CALCULATION TEST")
    print("="*60)
    
    # Test parameters (same as in your code)
    MARKER_SIZE = 21.25  # millimeters
    
    # Load camera calibration
    script_dir = os.path.dirname(os.path.abspath(__file__))
    calibration_path = os.path.join(script_dir, 'bin', 'camera_matrix.npz')
    
    try:
        with np.load(calibration_path) as X:
            K = X['camera_matrix']
            dist = X['dist']
        print(f"✓ Camera calibration loaded from {calibration_path}")
        print(f"Camera matrix:\n{K}")
        print(f"Distortion coefficients: {dist.flatten()}")
    except FileNotFoundError:
        print(f"✗ Camera calibration file not found at {calibration_path}")
        print("Cannot proceed with pose calculation test")
        return
    
    # Define 3D object points (same as in your code)
    obj_points = np.zeros((5, 3), np.float32)
    obj_points[1, 0], obj_points[1, 1] = -MARKER_SIZE/2, -MARKER_SIZE/2
    obj_points[2, 0], obj_points[2, 1] = MARKER_SIZE/2, -MARKER_SIZE/2
    obj_points[3, 0], obj_points[3, 1] = MARKER_SIZE/2, MARKER_SIZE/2
    obj_points[4, 0], obj_points[4, 1] = -MARKER_SIZE/2, MARKER_SIZE/2
    
    print(f"\n3D Object points (marker size: {MARKER_SIZE}mm):")
    for i, point in enumerate(obj_points):
        print(f"  Point {i}: ({point[0]:.2f}, {point[1]:.2f}, {point[2]:.2f})")
    
    # Test case 1: Marker directly in front of camera
    print(f"\n" + "="*40)
    print("TEST CASE 1: Marker directly in front")
    print("="*40)
    
    # Simulate marker corners for a marker 200mm away, centered
    z_distance = 200  # mm
    image_center_x, image_center_y = K[0,2], K[1,2]  # Principal point
    
    # Project the 3D marker corners to image coordinates
    marker_corners_3d = np.array([
        [-MARKER_SIZE/2, -MARKER_SIZE/2, z_distance],
        [MARKER_SIZE/2, -MARKER_SIZE/2, z_distance],
        [MARKER_SIZE/2, MARKER_SIZE/2, z_distance],
        [-MARKER_SIZE/2, MARKER_SIZE/2, z_distance]
    ])
    
    # Project to image coordinates
    projected_corners, _ = cv2.projectPoints(marker_corners_3d, 
                                           np.zeros(3), np.zeros(3), K, dist)
    projected_corners = projected_corners.reshape(-1, 2)
    
    print(f"Simulated marker corners at {z_distance}mm distance:")
    for i, corner in enumerate(projected_corners):
        print(f"  Corner {i}: ({corner[0]:.1f}, {corner[1]:.1f})")
    
    # Calculate center and create new corners array (same as your code)
    aruco_center = np.mean(projected_corners, axis=0)
    new_corners = np.vstack((aruco_center, projected_corners))
    
    print(f"Center point: ({aruco_center[0]:.1f}, {aruco_center[1]:.1f})")
    
    # Solve PnP
    success, rvec, tvec = cv2.solvePnP(obj_points, new_corners, K, dist)
    
    if success:
        print("✓ PnP solution found")
        
        # Apply the same transformations as your code
        rvec_flipped = -rvec.ravel()
        tvec_flipped = -tvec.ravel()
        
        R, _ = cv2.Rodrigues(rvec_flipped)
        realworld_tvec = np.dot(R, tvec_flipped)
        realworld_tvec[1], realworld_tvec[2] = -realworld_tvec[1], -realworld_tvec[2]
        
        pitch, roll, yaw = rotm2euler.rotation_matrix_to_euler_angles(R)
        pitch, roll, yaw = math.degrees(pitch), math.degrees(roll), math.degrees(yaw)
        
        print(f"Raw rvec: {rvec.ravel()}")
        print(f"Raw tvec: {tvec.ravel()}")
        print(f"Flipped rvec: {rvec_flipped}")
        print(f"Flipped tvec: {tvec_flipped}")
        print(f"Final position: ({realworld_tvec[0]:.1f}, {realworld_tvec[1]:.1f}, {realworld_tvec[2]:.1f}) mm")
        print(f"Final rotation: Roll={roll:.1f}°, Pitch={pitch:.1f}°, Yaw={yaw:.1f}°")
        print(f"Distance from camera: {np.linalg.norm(realworld_tvec):.1f}mm")
        
        # Validate results
        expected_distance = z_distance
        calculated_distance = np.linalg.norm(realworld_tvec)
        distance_error = abs(calculated_distance - expected_distance)
        
        print(f"\nValidation:")
        print(f"  Expected distance: {expected_distance}mm")
        print(f"  Calculated distance: {calculated_distance:.1f}mm")
        print(f"  Distance error: {distance_error:.1f}mm")
        
        if distance_error < 10:  # Within 1cm
            print("  ✓ Distance calculation appears correct")
        else:
            print("  ✗ Distance calculation may have issues")
            
        # Check if rotations are reasonable for a frontal marker
        if abs(roll) < 10 and abs(pitch) < 10 and abs(yaw) < 10:
            print("  ✓ Rotation values appear reasonable for frontal marker")
        else:
            print("  ⚠ Rotation values seem high for a frontal marker")
    else:
        print("✗ PnP solution failed")
    
    print(f"\n" + "="*60)
    print("Test complete. Check the validation results above.")
    print("If values seem incorrect, check:")
    print("1. Camera calibration accuracy")
    print("2. Marker size measurement")
    print("3. Coordinate system transformations")
    print("="*60)

if __name__ == '__main__':
    test_pose_calculation()