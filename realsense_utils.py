#!/usr/bin/env python3
"""
Utility functions for integrating RealSense depth camera with ArUco marker detection
These functions can be easily integrated into existing ArUco workflows
"""

import cv2
import numpy as np

try:
    import pyrealsense2 as rs
    REALSENSE_AVAILABLE = True
except ImportError:
    REALSENSE_AVAILABLE = False

def initialize_realsense_camera(width=640, height=480, fps=30):
    """
    Initialize RealSense camera with specified parameters
    
    Args:
        width: Image width
        height: Image height  
        fps: Frame rate
        
    Returns:
        (pipeline, align_object, depth_scale, color_intrinsics)
    """
    if not REALSENSE_AVAILABLE:
        raise ImportError("pyrealsense2 not available")
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Configure streams
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    
    # Start pipeline
    profile = pipeline.start(config)
    
    # Get depth scale
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = depth_sensor.get_depth_scale()
    
    # Get color intrinsics
    color_stream = profile.get_stream(rs.stream.color)
    color_intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
    
    # Create align object
    align = rs.align(rs.stream.color)
    
    return pipeline, align, depth_scale, color_intrinsics

def get_realsense_frames(pipeline, align):
    """
    Get aligned color and depth frames from RealSense
    
    Args:
        pipeline: RealSense pipeline
        align: Alignment object
        
    Returns:
        (color_image, depth_image) as numpy arrays, or (None, None) if failed
    """
    try:
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)
        
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()
        
        if not color_frame or not depth_frame:
            return None, None
            
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data())
        
        return color_image, depth_image
    except:
        return None, None

def pixel_to_3d_point(pixel_x, pixel_y, depth_value, depth_scale, intrinsics):
    """
    Convert 2D pixel coordinates to 3D world coordinates
    
    Args:
        pixel_x, pixel_y: Pixel coordinates
        depth_value: Raw depth value from depth image
        depth_scale: Depth scale factor
        intrinsics: Camera intrinsics
        
    Returns:
        3D point [x, y, z] in meters, or None if invalid depth
    """
    if depth_value == 0:
        return None
        
    depth_meters = depth_value * depth_scale
    point_3d = rs.rs2_deproject_pixel_to_point(intrinsics, [pixel_x, pixel_y], depth_meters)
    return np.array(point_3d)

def get_marker_center_3d(corners, depth_image, depth_scale, intrinsics):
    """
    Get 3D position of ArUco marker center using depth information
    
    Args:
        corners: ArUco marker corners (from cv2.aruco.detectMarkers)
        depth_image: Depth image
        depth_scale: Depth scale factor
        intrinsics: Camera intrinsics
        
    Returns:
        3D position [x, y, z] in meters, or None if invalid
    """
    # Calculate marker center from corners
    corner_points = corners[0]
    center_x = int(np.mean(corner_points[:, 0]))
    center_y = int(np.mean(corner_points[:, 1]))
    
    # Get depth at center
    depth_value = depth_image[center_y, center_x]
    
    return pixel_to_3d_point(center_x, center_y, depth_value, depth_scale, intrinsics)

def get_marker_corners_3d(corners, depth_image, depth_scale, intrinsics):
    """
    Get 3D positions of all ArUco marker corners using depth information
    
    Args:
        corners: ArUco marker corners
        depth_image: Depth image
        depth_scale: Depth scale factor
        intrinsics: Camera intrinsics
        
    Returns:
        List of 3D corner positions, or None for invalid corners
    """
    corner_points = corners[0]
    corners_3d = []
    
    for corner in corner_points:
        x, y = int(corner[0]), int(corner[1])
        depth_value = depth_image[y, x]
        point_3d = pixel_to_3d_point(x, y, depth_value, depth_scale, intrinsics)
        corners_3d.append(point_3d)
    
    return corners_3d

def enhance_aruco_pose_with_depth(rvec, tvec, corners, depth_image, depth_scale, intrinsics, blend_factor=0.8):
    """
    Enhance ArUco pose estimation by incorporating depth information
    
    Args:
        rvec, tvec: Pose from cv2.solvePnP
        corners: ArUco marker corners
        depth_image: Depth image
        depth_scale: Depth scale factor
        intrinsics: Camera intrinsics
        blend_factor: How much to blend depth vs traditional pose (0-1)
        
    Returns:
        Enhanced tvec with depth information
    """
    # Get 3D position from depth
    center_3d = get_marker_center_3d(corners, depth_image, depth_scale, intrinsics)
    
    if center_3d is not None:
        # Blend traditional pose with depth-based position
        enhanced_tvec = tvec.copy().ravel()
        
        # Z coordinate is typically most improved by depth
        enhanced_tvec[2] = blend_factor * center_3d[2] + (1 - blend_factor) * enhanced_tvec[2]
        
        # X and Y can also be enhanced
        enhanced_tvec[0] = blend_factor * center_3d[0] + (1 - blend_factor) * enhanced_tvec[0]
        enhanced_tvec[1] = blend_factor * center_3d[1] + (1 - blend_factor) * enhanced_tvec[1]
        
        return enhanced_tvec.reshape(-1, 1)
    
    return tvec

def create_depth_colormap(depth_image, alpha=0.03):
    """
    Create a colorized version of depth image for visualization
    
    Args:
        depth_image: Raw depth image
        alpha: Scale factor for visualization
        
    Returns:
        Colorized depth image
    """
    return cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=alpha), cv2.COLORMAP_JET)

def get_camera_matrix_from_realsense(intrinsics):
    """
    Convert RealSense intrinsics to OpenCV camera matrix format
    
    Args:
        intrinsics: RealSense camera intrinsics
        
    Returns:
        (K, dist) - Camera matrix and distortion coefficients for OpenCV
    """
    fx, fy = intrinsics.fx, intrinsics.fy
    cx, cy = intrinsics.ppx, intrinsics.ppy
    
    K = np.array([[fx, 0, cx],
                  [0, fy, cy],
                  [0, 0, 1]], dtype=np.float32)
    
    # RealSense provides distortion coefficients
    dist = np.array(intrinsics.coeffs, dtype=np.float32)
    
    return K, dist

# Example usage function
def example_usage():
    """
    Example of how to use these utility functions
    """
    if not REALSENSE_AVAILABLE:
        print("pyrealsense2 not available")
        return
    
    # Initialize camera
    pipeline, align, depth_scale, intrinsics = initialize_realsense_camera()
    
    # Setup ArUco detection
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
    
    # Handle different OpenCV versions
    try:
        # Try newer OpenCV version (4.7+)
        detector = cv2.aruco.ArucoDetector(aruco_dict)
        use_new_api = True
    except AttributeError:
        # Fall back to older OpenCV version
        detector = None
        detector_params = cv2.aruco.DetectorParameters_create()
        use_new_api = False
    
    # Get camera matrix for OpenCV
    K, dist = get_camera_matrix_from_realsense(intrinsics)
    
    try:
        while True:
            # Get frames
            color_image, depth_image = get_realsense_frames(pipeline, align)
            if color_image is None:
                continue
            
            # Detect markers
            gray = cv2.cvtColor(color_image, cv2.COLOR_BGR2GRAY)
            if use_new_api:
                corners, ids, _ = detector.detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict, parameters=detector_params)
            
            if len(corners) > 0:
                # Draw markers
                cv2.aruco.drawDetectedMarkers(color_image, corners, ids)
                
                for i, corner in enumerate(corners):
                    # Get 3D position from depth
                    position_3d = get_marker_center_3d(corner, depth_image, depth_scale, intrinsics)
                    
                    if position_3d is not None:
                        # Display position
                        center_x = int(np.mean(corner[0][:, 0]))
                        center_y = int(np.mean(corner[0][:, 1]))
                        
                        text = f"({position_3d[0]:.3f}, {position_3d[1]:.3f}, {position_3d[2]:.3f})"
                        cv2.putText(color_image, text, (center_x - 100, center_y - 20),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            
            # Show images
            cv2.imshow('Color', color_image)
            cv2.imshow('Depth', create_depth_colormap(depth_image))
            
            if cv2.waitKey(1) & 0xFF == 27:
                break
                
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    example_usage()