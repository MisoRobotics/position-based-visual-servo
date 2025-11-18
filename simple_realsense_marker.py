#!/usr/bin/env python3
"""
Simple example of using RealSense depth camera to get ArUco marker 3D position
This script demonstrates the core functionality without the full PBVS complexity
"""

import cv2
import cv2.aruco as aruco
import numpy as np

try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False
    print("Error: pyrealsense2 not available. Install with: pip install pyrealsense2")
    exit(1)

class SimpleRealSenseMarkerDetector:
    def __init__(self):
        # Configure RealSense pipeline
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        
        # Enable color and depth streams
        self.config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        
        # Start streaming
        self.profile = self.pipeline.start(self.config)
        
        # Get depth scale
        depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()
        
        # Get intrinsics for 3D projection
        color_stream = self.profile.get_stream(rs.stream.color)
        self.intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
        
        # Create alignment object to align depth to color
        self.align = rs.align(rs.stream.color)
        
        # Setup ArUco detection
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_250)
        
        # Handle different OpenCV versions
        try:
            # Try newer OpenCV version (4.7+)
            self.aruco_detector = aruco.ArucoDetector(self.aruco_dict)
            self.use_new_api = True
        except AttributeError:
            # Fall back to older OpenCV version
            self.aruco_detector = None
            self.detector_params = aruco.DetectorParameters_create()
            self.use_new_api = False
            print("Using older OpenCV ArUco API")
        
        print(f"RealSense initialized - Depth scale: {self.depth_scale}")
    
    def get_marker_3d_position(self, corners, depth_image):
        """
        Get 3D world position of ArUco marker center using depth data
        
        Args:
            corners: ArUco corner points from detection
            depth_image: Depth image from RealSense
            
        Returns:
            3D position [x, y, z] in meters, or None if invalid
        """
        # Calculate marker center
        corner_points = corners[0]
        center_x = int(np.mean(corner_points[:, 0]))
        center_y = int(np.mean(corner_points[:, 1]))
        
        # Get depth value at center (in depth units)
        depth_value = depth_image[center_y, center_x]
        
        if depth_value == 0:
            return None
            
        # Convert to meters
        depth_meters = depth_value * self.depth_scale
        
        # Convert 2D pixel + depth to 3D world coordinates
        point_3d = rs.rs2_deproject_pixel_to_point(
            self.intrinsics, [center_x, center_y], depth_meters)
        
        # Return as numpy array [x, y, z] in meters
        return np.array(point_3d)
    
    def detect_and_get_positions(self):
        """
        Main loop to detect markers and get their 3D positions
        """
        try:
            while True:
                # Get frames
                frames = self.pipeline.wait_for_frames()
                aligned_frames = self.align.process(frames)
                
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()
                
                if not color_frame or not depth_frame:
                    continue
                
                # Convert to numpy arrays
                color_image = np.asanyarray(color_frame.get_data())
                depth_image = np.asanyarray(depth_frame.get_data())
                
                # Convert to grayscale for ArUco detection
                gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
                
                # Detect ArUco markers
                if self.use_new_api:
                    corners, ids, _ = self.aruco_detector.detectMarkers(gray)
                else:
                    corners, ids, _ = aruco.detectMarkers(gray, self.aruco_dict, parameters=self.detector_params)
                
                # Process detected markers
                if len(corners) > 0 and ids is not None:
                    # Draw detected markers
                    aruco.drawDetectedMarkers(color_image, corners, ids)
                    
                    for i, corner in enumerate(corners):
                        marker_id = ids[i][0]
                        
                        # Get 3D position
                        position_3d = self.get_marker_3d_position(corner, depth_image)
                        
                        if position_3d is not None:
                            x, y, z = position_3d
                            
                            # Draw marker center
                            center_x = int(np.mean(corner[0][:, 0]))
                            center_y = int(np.mean(corner[0][:, 1]))
                            cv2.circle(color_image, (center_x, center_y), 5, (0, 255, 0), -1)
                            
                            # Display 3D position
                            position_text = f"ID{marker_id}: ({x:.3f}, {y:.3f}, {z:.3f})m"
                            cv2.putText(color_image, position_text, 
                                      (center_x - 100, center_y - 20),
                                      cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)
                            
                            # Print to console
                            print(f"Marker ID {marker_id} position: "
                                  f"X={x:.3f}m, Y={y:.3f}m, Z={z:.3f}m")
                
                # Create depth colormap for visualization
                depth_colormap = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET)
                
                # Display images
                cv2.imshow('ArUco Markers - Color', color_image)
                cv2.imshow('Depth', depth_colormap)
                
                # Exit on ESC key
                if cv2.waitKey(1) & 0xFF == 27:
                    break
                    
        except KeyboardInterrupt:
            print("\nStopping...")
        finally:
            self.pipeline.stop()
            cv2.destroyAllWindows()

def main():
    if not REALSENSE_AVAILABLE:
        print("RealSense library not available!")
        return
    
    print("Starting RealSense ArUco marker 3D position detection...")
    print("Place ArUco markers in view of the camera")
    print("Press ESC to exit")
    
    detector = SimpleRealSenseMarkerDetector()
    detector.detect_and_get_positions()

if __name__ == "__main__":
    main()