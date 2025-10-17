#!/usr/bin/env python3

import numpy as np
import os

def update_calibration_with_actual_dimensions():
    """Update existing calibration file to include your actual board dimensions"""
    
    calibration_path = "bin/camera_matrix.npz"
    
    if not os.path.exists(calibration_path):
        print(f"Error: No calibration file found at {calibration_path}")
        print("Please run camera calibration first.")
        return False
    
    try:
        # Load existing calibration
        with np.load(calibration_path) as data:
            camera_matrix = data['camera_matrix']
            dist = data['dist']
            calibration_error = data.get('calibration_error', 0)
            images_used = data.get('images_used', 0)
        
        # Save with your actual board dimensions
        np.savez(calibration_path,
                 camera_matrix=camera_matrix,
                 dist=dist,
                 calibration_error=calibration_error,
                 images_used=images_used,
                 square_length_mm=31.7,     # Your actual square size
                 marker_length_mm=23.40)    # Your actual marker size
        
        print("✓ Updated calibration file with your actual board dimensions:")
        print(f"  Square size: 31.7mm")
        print(f"  Marker size: 23.40mm")
        print(f"  File: {calibration_path}")
        print("✓ Your pose publisher will now use the correct dimensions")
        
        return True
        
    except Exception as e:
        print(f"Error updating calibration: {e}")
        return False

if __name__ == "__main__":
    print("Updating Calibration with Actual Board Dimensions")
    print("=" * 50)
    print("Board specifications:")
    print("- Square size: 31.7mm")
    print("- Marker size: 23.40mm")
    print("")
    update_calibration_with_actual_dimensions()