#!/bin/bash

# ArUco Checkerboard Calibration Launcher
# This script provides a simple interface for camera calibration

echo "=================================================="
echo "   ArUco Checkerboard Camera Calibration"
echo "=================================================="
echo ""

# Check if we're in the right directory
if [ ! -f "pbvs_pose_publisher.py" ]; then
    echo "Error: Please run this script from the position-based-visual-servo directory"
    echo "Current directory: $(pwd)"
    exit 1
fi

# Function to check Python dependencies
check_dependencies() {
    echo "Checking dependencies..."
    python3 -c "import cv2, numpy as np; print(f'✓ OpenCV version: {cv2.__version__}')" 2>/dev/null
    if [ $? -ne 0 ]; then
        echo "✗ Error: OpenCV not found. Please install: pip3 install opencv-python"
        exit 1
    fi
    
    python3 -c "import cv2.aruco; print('✓ ArUco module available')" 2>/dev/null
    if [ $? -ne 0 ]; then
        echo "✗ Error: ArUco module not found. Please install: pip3 install opencv-contrib-python"
        exit 1
    fi
    
    echo "✓ All dependencies available"
    echo ""
}

# Function to show calibration status
show_status() {
    echo "Current Calibration Status:"
    echo "------------------------"
    
    if [ -f "bin/camera_matrix.npz" ]; then
        echo "✓ Camera calibration file exists: bin/camera_matrix.npz"
        # Try to show calibration info
        python3 -c "
import numpy as np
try:
    with np.load('bin/camera_matrix.npz') as data:
        error = data.get('calibration_error', 'unknown')
        images = data.get('images_used', 'unknown')
        print(f'  Reprojection error: {error}')
        print(f'  Images used: {images}')
except Exception as e:
    print(f'  Error reading file: {e}')
" 2>/dev/null
    else
        echo "✗ No camera calibration found"
    fi
    
    if [ -d "calibration_data" ]; then
        image_count=$(find calibration_data/captured_images -name "*.jpg" 2>/dev/null | wc -l)
        echo "✓ Calibration data directory exists"
        echo "  Captured images: $image_count"
    else
        echo "✗ No calibration data directory"
    fi
    
    if [ -f "aruco_checkerboard.png" ]; then
        echo "✓ Calibration board pattern exists: aruco_checkerboard.png"
    else
        echo "✗ No calibration board pattern found"
    fi
    echo ""
}

# Function to print the board
print_board() {
    echo "PRINTING INSTRUCTIONS:"
    echo "====================="
    echo ""
    echo "1. Open the file: aruco_checkerboard.png"
    echo "2. Print at ACTUAL SIZE (100% scale, no fit-to-page)"
    echo "3. Verify with a ruler:"
    echo "   - Each square should be 40mm x 40mm"
    echo "   - Each ArUco marker should be 30mm x 30mm"
    echo "4. Mount on a flat, rigid surface (foam board recommended)"
    echo "5. Ensure good contrast and no wrinkles"
    echo ""
    echo "The board file is: $(pwd)/aruco_checkerboard.png"
    echo ""
}

# Function to run calibration
run_calibration() {
    echo "Starting ArUco checkerboard calibration..."
    echo ""
    python3 aruco_checkerboard_calibrator.py
}

# Function to test existing calibration
test_calibration() {
    if [ ! -f "bin/camera_matrix.npz" ]; then
        echo "Error: No calibration file found. Please run calibration first."
        return 1
    fi
    
    echo "Testing camera calibration..."
    echo "This will show original vs undistorted camera feed"
    echo "Press 'q' in the camera window to quit"
    echo ""
    read -p "Press Enter to start camera test..."
    
    python3 -c "
import sys
sys.path.append('.')
from aruco_checkerboard_calibrator import ArucoCheckerboardCalibrator
import numpy as np

calibrator = ArucoCheckerboardCalibrator()
try:
    with np.load('bin/camera_matrix.npz') as data:
        calibrator.camera_matrix = data['camera_matrix']
        calibrator.dist_coeffs = data['dist']
        calibrator.calibration_error = data.get('calibration_error', 0)
        print(f'Loaded calibration with error: {calibrator.calibration_error:.3f} pixels')
        calibrator.test_calibration(0)
except Exception as e:
    print(f'Error: {e}')
"
}

# Function to validate existing calibration
validate_pose_publisher() {
    echo "Validating pose publisher compatibility..."
    echo ""
    
    if [ ! -f "bin/camera_matrix.npz" ]; then
        echo "✗ No calibration file found for pose publisher"
        return 1
    fi
    
    python3 -c "
import numpy as np
import sys

try:
    # Test loading the calibration file like pose publisher does
    with np.load('bin/camera_matrix.npz') as X:
        K = X['camera_matrix']
        dist = X['dist']
    
    print('✓ Calibration file format is compatible')
    print(f'  Camera matrix shape: {K.shape}')
    print(f'  Distortion coeffs shape: {dist.shape}')
    
    # Check if the values are reasonable
    if K[0,0] > 0 and K[1,1] > 0:  # Check focal lengths
        print('✓ Camera matrix values appear valid')
    else:
        print('✗ Camera matrix values may be invalid')
        sys.exit(1)
        
except Exception as e:
    print(f'✗ Error loading calibration: {e}')
    sys.exit(1)
"
    
    if [ $? -eq 0 ]; then
        echo "✓ Calibration is ready for pose publisher"
    else
        echo "✗ Calibration file has issues"
        return 1
    fi
}

# Main menu
main_menu() {
    while true; do
        echo "What would you like to do?"
        echo ""
        echo "1. Check current calibration status"
        echo "2. Generate calibration board for printing"
        echo "3. Run full calibration process"
        echo "4. Test existing calibration"
        echo "5. Validate pose publisher compatibility" 
        echo "6. View calibration guide"
        echo "7. Exit"
        echo ""
        read -p "Select option (1-7): " choice
        echo ""
        
        case $choice in
            1)
                show_status
                ;;
            2)
                if [ ! -f "aruco_checkerboard.png" ]; then
                    echo "Generating calibration board..."
                    python3 -c "
from aruco_checkerboard_calibrator import ArucoCheckerboardCalibrator
calibrator = ArucoCheckerboardCalibrator()
calibrator.generate_calibration_board()
"
                fi
                print_board
                ;;
            3)
                check_dependencies
                run_calibration
                ;;
            4)
                test_calibration
                ;;
            5)
                validate_pose_publisher
                ;;
            6)
                if [ -f "ARUCO_CALIBRATION_GUIDE.md" ]; then
                    echo "Opening calibration guide..."
                    if command -v less >/dev/null 2>&1; then
                        less ARUCO_CALIBRATION_GUIDE.md
                    else
                        cat ARUCO_CALIBRATION_GUIDE.md
                    fi
                else
                    echo "Guide not found. Please check ARUCO_CALIBRATION_GUIDE.md"
                fi
                ;;
            7)
                echo "Goodbye!"
                exit 0
                ;;
            *)
                echo "Invalid option. Please select 1-7."
                echo ""
                ;;
        esac
    done
}

# Run the main menu
check_dependencies
show_status
main_menu