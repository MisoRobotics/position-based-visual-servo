#!/usr/bin/env python3
"""
Check RealSense depth sensor range and options
"""

import pyrealsense2 as rs
import numpy as np

def check_depth_sensor_options():
    """Check depth sensor options and range settings"""
    
    # Create a context
    ctx = rs.context()
    devices = ctx.query_devices()
    
    if len(devices) == 0:
        print("No RealSense devices found!")
        return
        
    device = devices[0]
    print(f"Device: {device.get_info(rs.camera_info.name)}")
    print(f"Serial: {device.get_info(rs.camera_info.serial_number)}")
    print(f"Firmware: {device.get_info(rs.camera_info.firmware_version)}")
    
    # Get the depth sensor
    depth_sensor = None
    for sensor in device.query_sensors():
        if sensor.is_depth_sensor():
            depth_sensor = sensor
            break
    
    if not depth_sensor:
        print("No depth sensor found!")
        return
        
    print(f"\nDepth Sensor: {depth_sensor.get_info(rs.camera_info.name)}")
    
    # Check sensor options
    print("\nDepth Sensor Options:")
    try:
        # Get all available options
        options = depth_sensor.get_supported_options()
        
        for option in options:
            try:
                option_range = depth_sensor.get_option_range(option)
                current_value = depth_sensor.get_option(option)
                option_desc = depth_sensor.get_option_description(option)
                
                print(f"  {option.name}:")
                print(f"    Description: {option_desc}")
                print(f"    Current: {current_value}")
                print(f"    Range: {option_range.min} - {option_range.max} (step: {option_range.step})")
                print(f"    Default: {option_range.default}")
                print()
                
            except Exception as e:
                print(f"  {option.name}: Could not read option - {e}")
                
    except Exception as e:
        print(f"Could not enumerate options: {e}")
    
    # Check depth scale
    print("Depth Scale Information:")
    try:
        # Create a pipeline to get depth scale
        pipeline = rs.pipeline()
        config = rs.config()
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
        
        profile = pipeline.start(config)
        depth_profile = rs.video_stream_profile(profile.get_stream(rs.stream.depth))
        depth_intrinsics = depth_profile.get_intrinsics()
        
        # Get depth scale
        depth_sensor = profile.get_device().first_depth_sensor()
        depth_scale = depth_sensor.get_depth_scale()
        
        print(f"  Depth Scale: {depth_scale} meters per unit")
        print(f"  This means each depth unit represents {depth_scale * 1000:.3f} mm")
        print(f"  Maximum depth value (65535 units) = {65535 * depth_scale:.3f} meters")
        
        pipeline.stop()
        
        # Calculate minimum and maximum meaningful distances
        min_distance = 1 * depth_scale  # Minimum non-zero depth value
        max_distance = 65535 * depth_scale  # Maximum depth value
        
        print(f"\nTheoretical Range:")
        print(f"  Minimum: {min_distance:.6f} m ({min_distance * 1000:.3f} mm)")
        print(f"  Maximum: {max_distance:.3f} m ({max_distance * 1000:.0f} mm)")
        
    except Exception as e:
        print(f"Could not determine depth scale: {e}")

def check_d415_specifications():
    """Check D415 specifications from Intel documentation"""
    print("\nIntel RealSense D415 Specifications (from documentation):")
    print("  Technology: Active IR Stereo")
    print("  Depth Field of View: 69° × 42°")
    print("  Minimum Depth Distance (Min-Z): 0.16 m (160 mm)")
    print("  Maximum Depth Distance (Max-Z): Approximately 10 m")
    print("  Depth Resolution: Up to 1280 × 720")
    print("  Depth Frame Rate: Up to 90 fps")
    print("  Depth Accuracy: <2% at 2 m")
    print("\nNote: The minimum distance of ~0.267m you're seeing might be:")
    print("  1. A safety margin applied by the RealSense SDK")
    print("  2. A calibrated minimum for reliable depth accuracy")
    print("  3. Related to the specific stereo baseline of the D415")
    print("\nThe D415 has a wider field of view but longer minimum distance")
    print("compared to the D435 due to its stereo camera baseline design.")

if __name__ == "__main__":
    print("=== RealSense D415 Depth Range Analysis ===\n")
    
    check_d415_specifications()
    print("\n" + "="*60)
    
    check_depth_sensor_options()