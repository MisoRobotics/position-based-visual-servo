#!/usr/bin/env python3

from custom_calibrator import CustomArucoCheckerboardCalibrator

def main():
    print("Camera Calibration for Your Specific Board")
    print("=" * 45)
    
    # Initialize calibrator with your actual measurements
    calibrator = CustomArucoCheckerboardCalibrator(
        square_length_mm=31.7,      # Your actual square size
        marker_length_mm=23.40,     # Your actual marker size
        squares_x=5,                # 5x7 board
        squares_y=7
    )
    
    print("\nThis will calibrate using your exact board:")
    print(f"- Square size: 31.7mm")
    print(f"- Marker size: 23.40mm") 
    print(f"- Board: 5x7 squares")
    print(f"- Dictionary: DICT_6X6_250")
    
    # Start the calibration process
    print("\nStarting calibration process...")
    print("1. First, capture calibration images")
    print("2. Then, run calibration")
    
    # Capture images
    print("\n" + "="*50)
    print("STEP 1: CAPTURING CALIBRATION IMAGES")
    print("="*50)
    
    num_images = 20
    camera_index = 0
    
    print(f"Will capture {num_images} images from camera {camera_index}")
    input("Press Enter when ready to start capturing...")
    
    if calibrator.capture_calibration_images(camera_index, num_images):
        print("\n" + "="*50)
        print("STEP 2: RUNNING CALIBRATION")
        print("="*50)
        
        if calibrator.calibrate_camera():
            calibrator.save_calibration()
            
            print("\n" + "="*50)
            print("CALIBRATION COMPLETE!")
            print("="*50)
            print("✓ Calibration successful!")
            print("✓ Files saved:")
            print("  - bin/camera_matrix.npz (for pose publisher)")
            print("  - calibration_data/camera_calibration_custom.npz")
            print("  - calibration_data/calibration_report.json")
            print("")
            print("Your pose publisher will now automatically use:")
            print(f"  - Square size: 31.7mm")
            print(f"  - Marker size: 23.40mm")
            print(f"  - Camera calibration from this session")
            
            # Test calibration
            test_choice = input("\nWould you like to test the calibration? (y/n): ").strip().lower()
            if test_choice == 'y':
                print("\nTesting calibration...")
                print("You'll see original vs undistorted camera feed")
                print("Press 'q' in the camera window to quit test")
                input("Press Enter to start test...")
                calibrator.test_calibration(camera_index)
        else:
            print("✗ Calibration failed. Try capturing more images.")
    else:
        print("✗ Image capture failed or cancelled.")

if __name__ == "__main__":
    main()