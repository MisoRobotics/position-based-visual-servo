#!/usr/bin/env python3

import numpy as np
import os

def main():
    print("Setting Up Calibration for Your Exact Board")
    print("=" * 45)
    print("Your board specifications:")
    print("- Square size: 31.7mm")
    print("- Marker size: 23.40mm") 
    print("- Board layout: 5x7 squares")
    print("")
    
    print("IMPORTANT CLARIFICATION:")
    print("- For CHECKERBOARD CALIBRATION: Uses square size (31.7mm)")
    print("- For INDIVIDUAL MARKER DETECTION: Uses marker size (23.40mm)")
    print("- Your pose publisher detects individual markers")
    print("")
    
    choice = input("Choose action:\n1. Update existing calibration with marker size\n2. Run new calibration with correct dimensions\n3. Both\nEnter choice (1-3): ").strip()
    
    if choice in ['1', '3']:
        update_existing_calibration()
    
    if choice in ['2', '3']:
        print("\nRunning new calibration...")
        run_new_calibration()

def update_existing_calibration():
    """Update existing calibration file"""
    calibration_path = "bin/camera_matrix.npz"
    
    if not os.path.exists(calibration_path):
        print(f"No existing calibration found at {calibration_path}")
        return False
    
    try:
        # Load existing calibration
        with np.load(calibration_path) as data:
            camera_matrix = data['camera_matrix']
            dist = data['dist']
            calibration_error = data.get('calibration_error', 0)
            images_used = data.get('images_used', 0)
        
        # Save with correct dimensions
        np.savez(calibration_path,
                 camera_matrix=camera_matrix,
                 dist=dist,
                 calibration_error=calibration_error,
                 images_used=images_used,
                 square_length_mm=31.7,     # For checkerboard calibration
                 marker_length_mm=23.40)    # For individual marker detection
        
        print("✓ Updated existing calibration with correct dimensions:")
        print(f"  - Square size: 31.7mm (for calibration)")
        print(f"  - Marker size: 23.40mm (for pose estimation)")
        print(f"  - File: {calibration_path}")
        
        return True
        
    except Exception as e:
        print(f"Error updating calibration: {e}")
        return False

def run_new_calibration():
    """Run new calibration with correct dimensions"""
    print("\nTo run new calibration with your exact dimensions:")
    print("python3 calibrate_actual_board.py")
    print("")
    print("This will:")
    print("- Use 31.7mm squares for calibration accuracy")
    print("- Save 23.40mm markers for pose estimation")
    print("- Create proper calibration files")
    
    run_now = input("Run calibration now? (y/n): ").strip().lower()
    if run_now == 'y':
        from custom_calibrator import CustomArucoCheckerboardCalibrator
        
        calibrator = CustomArucoCheckerboardCalibrator(
            square_length_mm=31.7,      # Your actual square size
            marker_length_mm=23.40,     # Your actual marker size
            squares_x=5,
            squares_y=7
        )
        
        print("\nCapturing calibration images...")
        if calibrator.capture_calibration_images(0, 20):
            print("Running calibration...")
            if calibrator.calibrate_camera():
                calibrator.save_calibration()
                print("✓ New calibration complete!")

def verify_setup():
    """Verify the current setup"""
    print("\nVerifying current setup...")
    
    calibration_path = "bin/camera_matrix.npz"
    if os.path.exists(calibration_path):
        try:
            with np.load(calibration_path) as data:
                if 'marker_length_mm' in data:
                    marker_size = data['marker_length_mm']
                    print(f"✓ Marker size in calibration: {marker_size:.2f}mm")
                    if abs(marker_size - 23.40) < 0.01:
                        print("✓ Correct marker size!")
                    else:
                        print(f"⚠ Expected 23.40mm, found {marker_size:.2f}mm")
                else:
                    print("⚠ No marker size in calibration file")
                
                if 'square_length_mm' in data:
                    square_size = data['square_length_mm']
                    print(f"✓ Square size in calibration: {square_size:.2f}mm")
                    if abs(square_size - 31.7) < 0.01:
                        print("✓ Correct square size!")
                    else:
                        print(f"⚠ Expected 31.7mm, found {square_size:.2f}mm")
        except Exception as e:
            print(f"Error reading calibration: {e}")
    else:
        print("⚠ No calibration file found")

if __name__ == "__main__":
    main()
    verify_setup()