#!/usr/bin/env python3
"""
Simple RealSense camera test script with conservative settings.
This script attempts to initialize the RealSense camera with minimal configuration.
"""

import pyrealsense2 as rs
import numpy as np
import cv2
import time

def test_realsense():
    """Test RealSense camera with conservative settings"""
    print("Testing RealSense camera initialization...")
    
    # Configure depth and color streams
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Use lower resolution and frame rate for stability
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
    
    try:
        print("Starting pipeline...")
        # Start streaming with a longer timeout
        pipeline.start(config)
        print("Pipeline started successfully!")
        
        # Create align object to align depth to color
        align_to = rs.stream.color
        align = rs.align(align_to)
        
        # Collect a few frames to let auto-exposure stabilize
        print("Waiting for camera to stabilize...")
        for i in range(30):
            frames = pipeline.wait_for_frames()
            print(f"Frame {i+1}/30 received")
        
        print("Camera stabilized. Testing frame capture...")
        
        # Test frame capture
        for i in range(5):
            print(f"Capturing frame {i+1}/5...")
            
            # Wait for a coherent pair of frames: depth and color
            frames = pipeline.wait_for_frames()
            aligned_frames = align.process(frames)
            
            depth_frame = aligned_frames.get_depth_frame()
            color_frame = aligned_frames.get_color_frame()
            
            if not depth_frame or not color_frame:
                print(f"  Frame {i+1}: Missing depth or color frame")
                continue
                
            # Convert images to numpy arrays
            depth_image = np.asanyarray(depth_frame.get_data())
            color_image = np.asanyarray(color_frame.get_data())
            
            print(f"  Frame {i+1}: Color shape: {color_image.shape}, Depth shape: {depth_image.shape}")
            print(f"  Frame {i+1}: Depth min: {np.min(depth_image)}, max: {np.max(depth_image)}")
            
            time.sleep(0.5)  # Brief delay between captures
        
        print("\n✅ RealSense camera test SUCCESSFUL!")
        print("Camera is working properly with conservative settings.")
        
        # Test depth value at center
        frames = pipeline.wait_for_frames()
        aligned_frames = align.process(frames)
        depth_frame = aligned_frames.get_depth_frame()
        
        if depth_frame:
            depth_image = np.asanyarray(depth_frame.get_data())
            center_y, center_x = depth_image.shape[0] // 2, depth_image.shape[1] // 2
            center_depth = depth_image[center_y, center_x]
            print(f"Center depth value: {center_depth} mm")
        
        return True
        
    except Exception as e:
        print(f"\n❌ RealSense test FAILED: {e}")
        return False
        
    finally:
        # Stop streaming
        try:
            pipeline.stop()
            print("Pipeline stopped cleanly")
        except:
            pass

def test_realsense_devices():
    """List available RealSense devices"""
    print("\nScanning for RealSense devices...")
    
    # Create a context object
    ctx = rs.context()
    devices = ctx.query_devices()
    
    if len(devices) == 0:
        print("No RealSense devices found!")
        return False
        
    print(f"Found {len(devices)} RealSense device(s):")
    
    for i, device in enumerate(devices):
        print(f"\nDevice {i}:")
        print(f"  Name: {device.get_info(rs.camera_info.name)}")
        print(f"  Serial: {device.get_info(rs.camera_info.serial_number)}")
        print(f"  Firmware: {device.get_info(rs.camera_info.firmware_version)}")
        
        # Check sensors
        sensors = device.query_sensors()
        print(f"  Sensors: {len(sensors)}")
        
        for j, sensor in enumerate(sensors):
            print(f"    Sensor {j}: {sensor.get_info(rs.camera_info.name)}")
    
    return True

if __name__ == "__main__":
    print("=== RealSense Simple Test ===\n")
    
    # First check for devices
    if not test_realsense_devices():
        exit(1)
    
    print("\n" + "="*50)
    
    # Test camera functionality
    success = test_realsense()
    
    if success:
        print("\n✅ All tests passed! RealSense camera is ready for use.")
    else:
        print("\n❌ Tests failed. Check camera connection and permissions.")
        exit(1)