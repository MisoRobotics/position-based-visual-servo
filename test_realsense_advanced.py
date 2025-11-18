#!/usr/bin/env python3
"""
Advanced RealSense troubleshooting script.
This script attempts different initialization strategies.
"""

import pyrealsense2 as rs
import numpy as np
import time

def test_individual_sensors():
    """Test sensors individually to isolate issues"""
    print("Testing individual sensors...")
    
    # Create a context and get the first device
    ctx = rs.context()
    devices = ctx.query_devices()
    
    if len(devices) == 0:
        print("No devices found")
        return False
        
    device = devices[0]
    print(f"Testing device: {device.get_info(rs.camera_info.name)}")
    
    # Test each sensor individually
    sensors = device.query_sensors()
    
    for i, sensor in enumerate(sensors):
        sensor_name = sensor.get_info(rs.camera_info.name)
        print(f"\nTesting sensor {i}: {sensor_name}")
        
        try:
            # Try to start this sensor
            profiles = sensor.get_stream_profiles()
            print(f"  Available profiles: {len(profiles)}")
            
            # Find a suitable profile
            suitable_profile = None
            for profile in profiles:
                if profile.fps() == 15 or profile.fps() == 6:  # Try very low fps
                    suitable_profile = profile
                    break
            
            if suitable_profile:
                print(f"  Using profile: {suitable_profile}")
                sensor.open(suitable_profile)
                sensor.start(lambda frame: None)  # Dummy callback
                
                print("  Sensor started successfully!")
                time.sleep(2)  # Let it run for a bit
                
                sensor.stop()
                sensor.close()
                print("  Sensor stopped successfully!")
                
            else:
                print("  No suitable profile found")
                
        except Exception as e:
            print(f"  Sensor test failed: {e}")
            try:
                sensor.stop()
                sensor.close()
            except:
                pass

def test_minimal_pipeline():
    """Test with absolute minimal configuration"""
    print("\nTesting minimal pipeline configuration...")
    
    pipeline = rs.pipeline()
    config = rs.config()
    
    # Try depth only, lowest resolution, lowest framerate
    config.enable_stream(rs.stream.depth, 424, 240, rs.format.z16, 6)
    
    try:
        print("Starting depth-only pipeline at 6fps...")
        profile = pipeline.start(config)
        
        print("Pipeline started! Waiting for frames...")
        
        for i in range(5):
            print(f"  Waiting for frame {i+1}...")
            frames = pipeline.wait_for_frames(10000)  # 10 second timeout
            depth_frame = frames.get_depth_frame()
            
            if depth_frame:
                depth_data = np.asanyarray(depth_frame.get_data())
                print(f"  Frame {i+1}: Got depth data shape {depth_data.shape}")
            else:
                print(f"  Frame {i+1}: No depth frame")
        
        pipeline.stop()
        print("Minimal pipeline test successful!")
        return True
        
    except Exception as e:
        print(f"Minimal pipeline test failed: {e}")
        try:
            pipeline.stop()
        except:
            pass
        return False

def check_usb_bandwidth():
    """Check USB bandwidth and power management"""
    print("\nChecking USB settings...")
    
    # Check USB power management
    import subprocess
    
    try:
        # Check if USB autosuspend is enabled
        result = subprocess.run(['find', '/sys/bus/usb/devices/', '-name', 'power'], 
                              capture_output=True, text=True)
        
        print("USB power management status:")
        for line in result.stdout.split('\n'):
            if line.strip():
                try:
                    with open(f"{line}/autosuspend", 'r') as f:
                        autosuspend = f.read().strip()
                    with open(f"{line}/control", 'r') as f:
                        control = f.read().strip()
                    print(f"  {line}: autosuspend={autosuspend}, control={control}")
                except:
                    pass
                    
    except Exception as e:
        print(f"Could not check USB power management: {e}")

def test_context_settings():
    """Test with different context settings"""
    print("\nTesting different context settings...")
    
    # Try with different context options
    ctx = rs.context()
    
    # Check if we can set any context attributes
    try:
        devices = ctx.query_devices()
        if len(devices) > 0:
            device = devices[0]
            
            # Try to get advanced mode
            if device.is_advanced_mode_supported():
                print("Advanced mode is supported")
                # Try enabling/disabling advanced mode
                try:
                    if not device.is_advanced_mode_enabled():
                        device.toggle_advanced_mode(True)
                        print("Enabled advanced mode")
                        time.sleep(2)  # Wait for device reset
                except Exception as e:
                    print(f"Could not enable advanced mode: {e}")
                    
    except Exception as e:
        print(f"Context settings test failed: {e}")

if __name__ == "__main__":
    print("=== Advanced RealSense Troubleshooting ===\n")
    
    check_usb_bandwidth()
    print("\n" + "="*50)
    
    test_context_settings()
    print("\n" + "="*50)
    
    test_individual_sensors()
    print("\n" + "="*50)
    
    test_minimal_pipeline()
    print("\n" + "="*50)
    
    print("\nTroubleshooting complete.")