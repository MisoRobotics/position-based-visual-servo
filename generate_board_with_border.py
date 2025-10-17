#!/usr/bin/env python3

from aruco_checkerboard_calibrator import ArucoCheckerboardCalibrator

def main():
    print("Generating ArUco Checkerboard with Black Border")
    print("=" * 50)
    
    calibrator = ArucoCheckerboardCalibrator()
    board_file = calibrator.generate_calibration_board('aruco_checkerboard_with_border.png', 1400)
    
    print(f"\n✓ New board generated: {board_file}")
    print("\nKey differences from your current board:")
    print("✓ Proper black border around the entire pattern")
    print("✓ Better detection reliability")
    print("✓ Standard format for camera calibration")
    
    print("\nIMPORTANT PRINTING NOTES:")
    print("- Print at 100% scale (no fit-to-page)")
    print("- Use white paper on black printer ink")
    print("- Verify dimensions with a ruler after printing")
    print("- Mount on rigid surface (foam board recommended)")
    print("- The black border is essential for detection!")

if __name__ == "__main__":
    main()