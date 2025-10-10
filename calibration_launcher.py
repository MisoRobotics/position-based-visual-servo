#!/usr/bin/env python3

import rospy
import sys
import os
import subprocess
import time

# Add the path to the pbvs_camera_selector
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from pbvs_camera_selector import CameraSelector

class CalibrationLauncher:
    """
    Calibration launcher that uses the same camera selection interface 
    as pbvs_pose_publisher for consistency.
    """
    
    def __init__(self):
        self.camera_selector = CameraSelector()
        self.selected_camera = None
        
    def run_camera_selection(self):
        """Run the camera selection process"""
        print("🎯 Fryer Slot Calibration - Camera Setup")
        print("=========================================")
        print("Using the same camera detection as pbvs_pose_publisher\\n")
        
        # Scan for cameras
        if not self.camera_selector.scan_cameras():
            print("❌ No cameras found. Please check camera connections.")
            return False
        
        # Display selection menu
        self.selected_camera = self.camera_selector.display_camera_selection()
        
        if not self.selected_camera:
            print("❌ No camera selected. Exiting.")
            return False
        
        return True
    
    def launch_camera(self):
        """Launch the selected camera"""
        if not self.selected_camera:
            return False
        
        print(f"\\n🎥 Starting camera {self.selected_camera['device']}...")
        
        # Get launch arguments
        args = self.camera_selector.get_launch_args()
        
        # Build launch command
        cmd = [
            'roslaunch',
            'position_based_visual_servo',
            'arducam_camera.launch',
            f"video_device:={args['video_device']}",
            f"camera_name:={args['camera_name']}",
            f"camera_type:={args['camera_type']}",
            f"image_width:={args['image_width']}",
            f"image_height:={args['image_height']}",
            f"framerate:={args['framerate']}"
        ]
        
        print(f"📡 Launch command: {' '.join(cmd)}")
        
        # Launch camera in background
        try:
            self.camera_process = subprocess.Popen(cmd)
            time.sleep(3)  # Wait for camera to start
            
            # Check if camera topics are available
            topic_check = subprocess.run([
                'rostopic', 'list'
            ], capture_output=True, text=True, timeout=5)
            
            expected_topic = f"/cameras/{args['camera_name']}/{args['camera_type']}/camera_info"
            if expected_topic in topic_check.stdout:
                print(f"✅ Camera topics active: {expected_topic}")
                return True
            else:
                print(f"❌ Camera topics not found. Expected: {expected_topic}")
                return False
                
        except Exception as e:
            print(f"❌ Failed to launch camera: {e}")
            return False
    
    def launch_calibration(self):
        """Launch the calibration process"""
        if not self.selected_camera:
            return False
        
        print("\\n🎯 Starting fryer_3_right_slot calibration...")
        print("=" * 50)
        
        args = self.camera_selector.get_launch_args()
        
        # Build calibration launch command
        cmd = [
            'roslaunch',
            'position_based_visual_servo',
            'fryer_slot_calibration.launch',
            f"camera_name:={args['camera_name']}",
            f"camera_type:={args['camera_type']}",
            'enable_camera:=false'  # Camera already running
        ]
        
        print(f"🚀 Calibration command: {' '.join(cmd)}")
        print("\\nInstructions:")
        print("1. 📍 Place a basket with ArUco marker at fryer_3_right_slot")
        print("2. 🔄 Gently move the basket within the slot (small movements)")
        print("3. ⏳ Wait for system to collect 20+ observations")
        print("4. 📋 System will output tf_static command for calibration")
        print("\\nStarting calibration in 3 seconds...")
        
        time.sleep(3)
        
        try:
            # Run calibration (blocking)
            subprocess.run(cmd)
            print("\\n🏁 Calibration process completed!")
            
        except KeyboardInterrupt:
            print("\\n\\n🛑 Calibration interrupted by user")
        except Exception as e:
            print(f"\\n❌ Calibration error: {e}")
    
    def cleanup(self):
        """Cleanup processes"""
        if hasattr(self, 'camera_process'):
            try:
                self.camera_process.terminate()
                print("🧹 Camera process terminated")
            except:
                pass

def main():
    """Main calibration launcher"""
    rospy.init_node('calibration_launcher', anonymous=True)
    
    launcher = CalibrationLauncher()
    
    try:
        # Step 1: Camera selection
        if not launcher.run_camera_selection():
            sys.exit(1)
        
        # Step 2: Launch camera
        if not launcher.launch_camera():
            print("❌ Failed to start camera. Check camera connection and permissions.")
            sys.exit(1)
        
        # Step 3: Launch calibration
        launcher.launch_calibration()
        
    except KeyboardInterrupt:
        print("\\n\\n👋 Calibration cancelled by user")
    except Exception as e:
        print(f"\\n❌ Error: {e}")
    finally:
        launcher.cleanup()

if __name__ == '__main__':
    main()