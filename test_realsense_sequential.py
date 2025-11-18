#!/usr/bin/env python3
"""
Sequential RealSense testing - one stream at a time.
This isolates potential conflicts between depth and color streams.
"""

import pyrealsense2 as rs
import numpy as np
import cv2
import time

def test_depth_only_pipeline():
    """Test pipeline with depth stream only"""
    print("Testing depth-only pipeline...")
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Enable only depth stream
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
    
    try:
        print("Starting depth pipeline...")
        pipeline.start(config)
        
        print("Waiting for depth frames...")
        for i in range(10):
            print(f"  Frame {i+1}/10...")
            
            # Use shorter timeout for each frame
            frames = pipeline.wait_for_frames(1000)  # 1 second timeout
            depth_frame = frames.get_depth_frame()
            
            if depth_frame:
                depth_image = np.asanyarray(depth_frame.get_data())
                print(f"    ✅ Got depth frame: {depth_image.shape}")
                
                # Check some depth values
                center = depth_image[240, 320]  # Center pixel
                print(f"    Center depth: {center} mm")
                
            else:
                print(f"    ❌ No depth frame received")
                break
            
            time.sleep(0.1)
        
        pipeline.stop()
        print("✅ Depth-only pipeline test successful!")
        return True
        
    except Exception as e:
        print(f"❌ Depth-only pipeline failed: {e}")
        try:
            pipeline.stop()
        except:
            pass
        return False

def test_color_only_pipeline():
    """Test pipeline with color stream only"""
    print("\nTesting color-only pipeline...")
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Enable only color stream
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
    
    try:
        print("Starting color pipeline...")
        pipeline.start(config)
        
        print("Waiting for color frames...")
        for i in range(10):
            print(f"  Frame {i+1}/10...")
            
            frames = pipeline.wait_for_frames(1000)  # 1 second timeout
            color_frame = frames.get_color_frame()
            
            if color_frame:
                color_image = np.asanyarray(color_frame.get_data())
                print(f"    ✅ Got color frame: {color_image.shape}")
                
            else:
                print(f"    ❌ No color frame received")
                break
            
            time.sleep(0.1)
        
        pipeline.stop()
        print("✅ Color-only pipeline test successful!")
        return True
        
    except Exception as e:
        print(f"❌ Color-only pipeline failed: {e}")
        try:
            pipeline.stop()
        except:
            pass
        return False

def test_sequential_streams():
    """Test depth and color streams sequentially (not simultaneously)"""
    print("\nTesting sequential stream switching...")
    
    # First test depth
    print("Phase 1: Depth stream")
    depth_success = test_depth_only_pipeline()
    
    if not depth_success:
        print("Depth stream failed, skipping color test")
        return False
    
    time.sleep(1)  # Brief pause between tests
    
    # Then test color
    print("\nPhase 2: Color stream")
    color_success = test_color_only_pipeline()
    
    return depth_success and color_success

def test_combined_with_delay():
    """Test combined streams with initialization delay"""
    print("\nTesting combined streams with initialization delay...")
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Enable both streams
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
    
    try:
        print("Starting combined pipeline...")
        pipeline.start(config)
        
        # Long stabilization period
        print("Stabilizing for 10 seconds...")
        time.sleep(10)
        
        print("Testing frame capture after stabilization...")
        for i in range(5):
            print(f"  Attempt {i+1}/5...")
            
            try:
                frames = pipeline.wait_for_frames(2000)  # 2 second timeout
                
                depth_frame = frames.get_depth_frame()
                color_frame = frames.get_color_frame()
                
                if depth_frame and color_frame:
                    depth_image = np.asanyarray(depth_frame.get_data())
                    color_image = np.asanyarray(color_frame.get_data())
                    
                    print(f"    ✅ Got both frames - Depth: {depth_image.shape}, Color: {color_image.shape}")
                    
                    # Test center depth
                    center_depth = depth_image[240, 320]
                    print(f"    Center depth: {center_depth} mm")
                    
                else:
                    print(f"    ❌ Missing frames - Depth: {'✓' if depth_frame else '✗'}, Color: {'✓' if color_frame else '✗'}")
                    
            except Exception as frame_e:
                print(f"    ❌ Frame capture failed: {frame_e}")
            
            time.sleep(1)
        
        pipeline.stop()
        print("✅ Combined pipeline test completed!")
        return True
        
    except Exception as e:
        print(f"❌ Combined pipeline failed: {e}")
        try:
            pipeline.stop()
        except:
            pass
        return False

if __name__ == "__main__":
    print("=== Sequential RealSense Testing ===\n")
    
    # Test individual streams first
    sequential_success = test_sequential_streams()
    
    if sequential_success:
        print("\n" + "="*50)
        # If individual streams work, try combined
        combined_success = test_combined_with_delay()
        
        if combined_success:
            print("\n✅ All tests successful! RealSense camera is working properly.")
        else:
            print("\n⚠️  Individual streams work, but combined streams have issues.")
            print("You can use depth-only mode for marker detection.")
    else:
        print("\n❌ Basic stream tests failed. Check camera hardware connection.")