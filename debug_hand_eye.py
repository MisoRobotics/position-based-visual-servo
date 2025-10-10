#!/usr/bin/env python3

"""
Debug script to test hand-eye calibration with known good data
"""

import numpy as np
import cv2

def test_hand_eye_calibration():
    """Test hand-eye calibration with synthetic data"""
    print("🧪 Testing hand-eye calibration with synthetic data...")
    
    # Create synthetic calibration data
    # Simulate a camera mounted 10cm forward, 5cm right, 15cm up from gripper
    # with 30-degree rotation around Y-axis
    true_translation = np.array([0.10, 0.05, 0.15]).reshape(3, 1)  # 10cm, 5cm, 15cm
    true_rotation = cv2.Rodrigues(np.array([0, 0.5236, 0]))[0]  # 30 degrees around Y
    
    print(f"True camera offset: {true_translation.flatten()}")
    print(f"True rotation angles: [0, 30°, 0]")
    
    # Generate synthetic robot poses and marker observations
    R_gripper2base = []
    t_gripper2base = []
    R_target2cam = []
    t_target2cam = []
    
    # Fixed marker position in world
    marker_pos_world = np.array([1.0, 0.5, 0.8]).reshape(3, 1)
    marker_rot_world = np.eye(3)
    
    for i in range(10):
        # Vary gripper pose
        angle = i * 0.2  # Vary rotation
        gripper_rot = cv2.Rodrigues(np.array([0, 0, angle]))[0]
        gripper_pos = np.array([0.5 + i*0.1, 0.3, 1.0]).reshape(3, 1)
        
        # Calculate what camera would see
        # Transform marker from world to gripper frame
        marker_in_gripper = gripper_rot.T @ (marker_pos_world - gripper_pos)
        
        # Transform from gripper to camera frame
        marker_in_camera = true_rotation.T @ (marker_in_gripper - true_translation)
        
        # Store the data
        R_gripper2base.append(gripper_rot)
        t_gripper2base.append(gripper_pos)
        R_target2cam.append(marker_rot_world)  # Marker orientation doesn't change
        t_target2cam.append(marker_in_camera)
    
    # Run hand-eye calibration
    try:
        R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
            R_gripper2base=R_gripper2base,
            t_gripper2base=t_gripper2base,
            R_target2cam=R_target2cam,
            t_target2cam=t_target2cam,
            method=cv2.CALIB_HAND_EYE_TSAI
        )
        
        # Convert to gripper->camera transform
        R_gripper2cam = R_cam2gripper.T
        t_gripper2cam = -R_gripper2cam @ t_cam2gripper
        
        print("\\n✅ Calibration Results:")
        print(f"Estimated translation: {t_gripper2cam.flatten()}")
        print(f"True translation:      {true_translation.flatten()}")
        print(f"Error: {np.linalg.norm(t_gripper2cam - true_translation):.4f}m")
        
        if np.linalg.norm(t_gripper2cam - true_translation) < 0.01:
            print("🎯 Calibration is working correctly!")
            return True
        else:
            print("⚠️  Large calibration error detected")
            return False
            
    except Exception as e:
        print(f"❌ Calibration failed: {e}")
        return False

if __name__ == '__main__':
    test_hand_eye_calibration()