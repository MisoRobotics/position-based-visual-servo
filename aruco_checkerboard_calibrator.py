#!/usr/bin/env python3

import cv2
import cv2.aruco as aruco
import numpy as np
import os
import glob
import json
from datetime import datetime

class ArucoCheckerboardCalibrator:
    def __init__(self):
        # ArUco checkerboard parameters
        self.squares_x = 5  # Number of squares in X direction
        self.squares_y = 7  # Number of squares in Y direction
        self.square_length = 0.04  # Length of each square in meters (4cm)
        self.marker_length = 0.03  # Length of ArUco marker in meters (3cm)
        self.aruco_dict_type = aruco.DICT_6X6_250  # ArUco dictionary
        
        # Calibration data storage
        self.all_corners = []
        self.all_ids = []
        self.all_img_points = []
        self.all_obj_points = []
        self.images_used = []
        
        # Camera parameters
        self.camera_matrix = None
        self.dist_coeffs = None
        self.calibration_error = None
        
        # Create output directory
        self.output_dir = "calibration_data"
        os.makedirs(self.output_dir, exist_ok=True)
        os.makedirs(os.path.join(self.output_dir, "captured_images"), exist_ok=True)
        
        # Initialize ArUco dictionary and board
        self.aruco_dict = aruco.getPredefinedDictionary(self.aruco_dict_type)
        self.board = aruco.CharucoBoard(
            (self.squares_x, self.squares_y),
            self.square_length,
            self.marker_length,
            self.aruco_dict
        )
        
        # Create detector parameters
        try:
            # For newer OpenCV versions (4.7+)
            self.detector_params = aruco.DetectorParameters()
            self.aruco_detector = aruco.ArucoDetector(self.aruco_dict, self.detector_params)
        except AttributeError:
            # For older OpenCV versions
            self.detector_params = aruco.DetectorParameters_create()
            self.aruco_detector = None
        
        print("ArUco Checkerboard Calibrator Initialized")
        print(f"Board: {self.squares_x}x{self.squares_y} squares")
        print(f"Square length: {self.square_length*1000:.1f}mm")
        print(f"Marker length: {self.marker_length*1000:.1f}mm")
        print(f"ArUco dictionary: {self.aruco_dict_type}")
    
    def generate_calibration_board(self, output_path="aruco_checkerboard.png", size_pixels=1200):
        """Generate and save the ArUco checkerboard pattern"""
        print(f"\nGenerating ArUco checkerboard pattern...")
        
        # Calculate board dimensions in pixels (leaving room for border)
        border_size = 100  # Border size in pixels
        available_size = size_pixels - (2 * border_size)
        squares_per_side = max(self.squares_x, self.squares_y)
        square_size_pixels = available_size // squares_per_side
        
        # Adjust size to fit the board properly
        board_width = self.squares_x * square_size_pixels
        board_height = self.squares_y * square_size_pixels
        
        # Generate the board image
        board_image = self.board.generateImage((board_width, board_height))
        
        # Create final image with black border
        final_width = board_width + (2 * border_size)
        final_height = board_height + (2 * border_size)
        final_image = np.zeros((final_height, final_width), dtype=np.uint8)  # Black background
        
        # Place the board in the center
        start_y = border_size
        end_y = start_y + board_height
        start_x = border_size
        end_x = start_x + board_width
        final_image[start_y:end_y, start_x:end_x] = board_image
        
        # Save the board with border
        cv2.imwrite(output_path, final_image)
        
        print(f"✓ ArUco checkerboard saved as: {output_path}")
        print(f"  Image size: {final_width}x{final_height} pixels (including {border_size}px border)")
        print(f"  Board size: {board_width}x{board_height} pixels")
        print(f"  Square size: {square_size_pixels} pixels")
        print("\nPRINTING INSTRUCTIONS:")
        print("1. Print this image at actual size (no scaling)")
        print("2. Mount on a flat, rigid surface")
        print("3. Ensure the printed squares match the specified physical dimensions")
        print(f"   - Each square should be {self.square_length*1000:.1f}mm x {self.square_length*1000:.1f}mm")
        print(f"   - Each ArUco marker should be {self.marker_length*1000:.1f}mm x {self.marker_length*1000:.1f}mm")
        print("4. Keep the board flat and avoid wrinkles or bends")
        print("5. The black border helps with detection - keep it visible")
        
        return output_path
    
    def detect_board_in_image(self, image):
        """Detect ArUco checkerboard in an image"""
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        
        # Detect ArUco markers
        if self.aruco_detector is not None:
            # For newer OpenCV versions
            corners, ids, rejected = self.aruco_detector.detectMarkers(gray)
        else:
            # For older OpenCV versions
            corners, ids, rejected = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.detector_params)
        
        if ids is not None and len(ids) > 4:  # Need at least 5 markers for good calibration
            # Interpolate CharUco corners
            try:
                # For newer OpenCV versions
                if hasattr(aruco, 'CharucoDetector'):
                    charuco_detector = aruco.CharucoDetector(self.board)
                    charuco_corners, charuco_ids, marker_corners, marker_ids = charuco_detector.detectBoard(gray)
                else:
                    # For older OpenCV versions
                    ret, charuco_corners, charuco_ids = aruco.interpolateCornersCharuco(
                        corners, ids, gray, self.board
                    )
                    if ret > 0:
                        return charuco_corners, charuco_ids, corners, ids
                    else:
                        return None, None, corners, ids
                
                if charuco_corners is not None and len(charuco_corners) > 4:
                    return charuco_corners, charuco_ids, corners, ids
            except Exception as e:
                print(f"Error in CharUco detection: {e}")
        
        return None, None, corners, ids
    
    def capture_calibration_images(self, camera_index=0, num_images=20):
        """Capture calibration images interactively"""
        print(f"\nStarting calibration image capture...")
        print(f"Target: {num_images} good images")
        print("\nControls:")
        print("  SPACE - Capture image")
        print("  'q' - Quit capture")
        print("  'r' - Reset captured images")
        print("\nTips for good calibration:")
        print("- Move the board to different positions and orientations")
        print("- Include images with the board at different distances")
        print("- Tilt the board at various angles")
        print("- Cover all areas of the camera's field of view")
        print("- Ensure good lighting and focus")
        
        cap = cv2.VideoCapture(camera_index)
        if not cap.isOpened():
            print(f"Error: Could not open camera {camera_index}")
            return False
        
        # Set camera properties
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        
        captured_count = 0
        
        while captured_count < num_images:
            ret, frame = cap.read()
            if not ret:
                print("Error reading frame")
                break
            
            # Detect board in current frame
            charuco_corners, charuco_ids, marker_corners, marker_ids = self.detect_board_in_image(frame)
            
            # Draw detection results
            display_frame = frame.copy()
            
            # Draw ArUco markers
            if marker_ids is not None:
                aruco.drawDetectedMarkers(display_frame, marker_corners, marker_ids)
            
            # Draw CharUco corners
            if charuco_corners is not None:
                aruco.drawDetectedCornersCharuco(display_frame, charuco_corners, charuco_ids)
                
                # Show detection quality
                quality_text = f"Detected: {len(charuco_corners)} corners"
                color = (0, 255, 0) if len(charuco_corners) > 10 else (0, 165, 255)
                cv2.putText(display_frame, quality_text, (10, 30), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2)
            else:
                cv2.putText(display_frame, "Board not detected", (10, 30), 
                           cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            
            # Show capture progress
            progress_text = f"Captured: {captured_count}/{num_images}"
            cv2.putText(display_frame, progress_text, (10, 70), 
                       cv2.FONT_HERSHEY_SIMPLEX, 1, (255, 255, 255), 2)
            
            # Show instructions
            cv2.putText(display_frame, "SPACE: Capture, Q: Quit, R: Reset", (10, display_frame.shape[0] - 20), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            
            cv2.imshow('Calibration Capture', display_frame)
            
            key = cv2.waitKey(1) & 0xFF
            
            if key == ord(' '):  # Space to capture
                if charuco_corners is not None and len(charuco_corners) > 8:
                    # Save image and detection data
                    img_filename = os.path.join(self.output_dir, "captured_images", f"calibration_{captured_count:03d}.jpg")
                    cv2.imwrite(img_filename, frame)
                    
                    # Store detection data
                    self.all_corners.append(marker_corners)
                    self.all_ids.append(marker_ids)
                    self.all_img_points.append(charuco_corners)
                    self.all_obj_points.append(charuco_ids)
                    self.images_used.append(img_filename)
                    
                    captured_count += 1
                    print(f"✓ Captured image {captured_count}/{num_images} - {len(charuco_corners)} corners detected")
                else:
                    print("✗ Poor detection - move board to better position")
            
            elif key == ord('q'):  # Quit
                print("\nCapture cancelled by user")
                break
            
            elif key == ord('r'):  # Reset
                print("Resetting captured images...")
                self.all_corners.clear()
                self.all_ids.clear()
                self.all_img_points.clear()
                self.all_obj_points.clear()
                self.images_used.clear()
                captured_count = 0
        
        cap.release()
        cv2.destroyAllWindows()
        
        print(f"\nCapture complete! Collected {len(self.images_used)} images")
        return len(self.images_used) > 0
    
    def calibrate_camera(self):
        """Perform camera calibration using collected images"""
        if len(self.all_img_points) < 5:
            print("Error: Need at least 5 good images for calibration")
            return False
        
        print(f"\nPerforming camera calibration with {len(self.all_img_points)} images...")
        
        # Get image size from first image
        if self.images_used:
            first_img = cv2.imread(self.images_used[0])
            image_size = (first_img.shape[1], first_img.shape[0])  # (width, height)
        else:
            print("Error: No images found")
            return False
        
        try:
            # Perform CharUco calibration
            ret, camera_matrix, dist_coeffs, rvecs, tvecs = aruco.calibrateCameraCharuco(
                self.all_img_points,
                self.all_obj_points,
                self.board,
                image_size,
                None,
                None
            )
            
            if ret:
                self.camera_matrix = camera_matrix
                self.dist_coeffs = dist_coeffs
                
                # Calculate reprojection error
                total_error = 0
                total_points = 0
                
                for i in range(len(self.all_img_points)):
                    img_points = self.all_img_points[i]
                    obj_points = self.board.getChessboardCorners()[self.all_obj_points[i]]
                    
                    projected_points, _ = cv2.projectPoints(
                        obj_points, rvecs[i], tvecs[i], camera_matrix, dist_coeffs
                    )
                    
                    error = cv2.norm(img_points, projected_points, cv2.NORM_L2) / len(projected_points)
                    total_error += error * len(projected_points)
                    total_points += len(projected_points)
                
                self.calibration_error = total_error / total_points
                
                print("✓ Camera calibration successful!")
                print(f"  Reprojection error: {self.calibration_error:.3f} pixels")
                print(f"  Images used: {len(self.all_img_points)}")
                
                # Display calibration results
                print("\nCamera Matrix:")
                print(self.camera_matrix)
                print("\nDistortion Coefficients:")
                print(self.dist_coeffs.ravel())
                
                return True
            else:
                print("✗ Camera calibration failed")
                return False
                
        except Exception as e:
            print(f"Error during calibration: {e}")
            return False
    
    def save_calibration(self, filename="camera_calibration.npz"):
        """Save calibration results"""
        if self.camera_matrix is None:
            print("Error: No calibration data to save")
            return False
        
        # Save to output directory
        filepath = os.path.join(self.output_dir, filename)
        
        np.savez(filepath,
                 camera_matrix=self.camera_matrix,
                 dist=self.dist_coeffs,
                 calibration_error=self.calibration_error,
                 images_used=len(self.images_used))
        
        # Also save to the bin directory for compatibility with existing code
        bin_dir = "bin"
        os.makedirs(bin_dir, exist_ok=True)
        bin_filepath = os.path.join(bin_dir, "camera_matrix.npz")
        
        np.savez(bin_filepath,
                 camera_matrix=self.camera_matrix,
                 dist=self.dist_coeffs,
                 calibration_error=self.calibration_error,
                 images_used=len(self.images_used))
        
        # Save calibration report
        report = {
            "calibration_date": datetime.now().isoformat(),
            "board_parameters": {
                "squares_x": self.squares_x,
                "squares_y": self.squares_y,
                "square_length_m": self.square_length,
                "marker_length_m": self.marker_length,
                "aruco_dict": str(self.aruco_dict_type)
            },
            "calibration_results": {
                "reprojection_error": float(self.calibration_error),
                "images_used": len(self.images_used),
                "camera_matrix": self.camera_matrix.tolist(),
                "distortion_coefficients": self.dist_coeffs.ravel().tolist()
            },
            "image_files": self.images_used
        }
        
        report_filepath = os.path.join(self.output_dir, "calibration_report.json")
        with open(report_filepath, 'w') as f:
            json.dump(report, f, indent=2)
        
        print(f"✓ Calibration saved to:")
        print(f"  {filepath}")
        print(f"  {bin_filepath}")
        print(f"  {report_filepath}")
        
        return True
    
    def test_calibration(self, camera_index=0):
        """Test the calibration by showing undistorted images"""
        if self.camera_matrix is None:
            print("Error: No calibration data loaded")
            return
        
        print("\nTesting calibration...")
        print("Press 'q' to quit test")
        
        cap = cv2.VideoCapture(camera_index)
        if not cap.isOpened():
            print(f"Error: Could not open camera {camera_index}")
            return
        
        while True:
            ret, frame = cap.read()
            if not ret:
                break
            
            # Undistort the image
            undistorted = cv2.undistort(frame, self.camera_matrix, self.dist_coeffs)
            
            # Show side by side comparison
            comparison = np.hstack([frame, undistorted])
            
            # Add labels
            cv2.putText(comparison, "Original", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            cv2.putText(comparison, "Undistorted", (frame.shape[1] + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            
            cv2.imshow('Calibration Test', comparison)
            
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        
        cap.release()
        cv2.destroyAllWindows()

def main():
    print("ArUco Checkerboard Camera Calibration")
    print("=" * 50)
    
    calibrator = ArucoCheckerboardCalibrator()
    
    while True:
        print("\nOptions:")
        print("1. Generate calibration board")
        print("2. Capture calibration images")
        print("3. Calibrate camera")
        print("4. Test calibration")
        print("5. Load existing calibration")
        print("6. Exit")
        
        choice = input("\nSelect option (1-6): ").strip()
        
        if choice == '1':
            board_file = calibrator.generate_calibration_board()
            print(f"\nBoard generated: {board_file}")
            
        elif choice == '2':
            num_images = input("Number of images to capture (default 20): ").strip()
            try:
                num_images = int(num_images) if num_images else 20
            except ValueError:
                num_images = 20
            
            camera_index = input("Camera index (default 0): ").strip()
            try:
                camera_index = int(camera_index) if camera_index else 0
            except ValueError:
                camera_index = 0
            
            calibrator.capture_calibration_images(camera_index, num_images)
            
        elif choice == '3':
            if calibrator.calibrate_camera():
                calibrator.save_calibration()
            
        elif choice == '4':
            camera_index = input("Camera index (default 0): ").strip()
            try:
                camera_index = int(camera_index) if camera_index else 0
            except ValueError:
                camera_index = 0
            
            calibrator.test_calibration(camera_index)
            
        elif choice == '5':
            calib_file = input("Calibration file path (default: calibration_data/camera_calibration.npz): ").strip()
            if not calib_file:
                calib_file = "calibration_data/camera_calibration.npz"
            
            try:
                with np.load(calib_file) as data:
                    calibrator.camera_matrix = data['camera_matrix']
                    calibrator.dist_coeffs = data['dist']
                    calibrator.calibration_error = data['calibration_error']
                    print(f"✓ Calibration loaded from {calib_file}")
                    print(f"  Reprojection error: {calibrator.calibration_error:.3f} pixels")
            except Exception as e:
                print(f"Error loading calibration: {e}")
        
        elif choice == '6':
            print("Goodbye!")
            break
        
        else:
            print("Invalid choice. Please select 1-6.")

if __name__ == "__main__":
    main()