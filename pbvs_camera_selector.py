#!/usr/bin/env python3

import cv2
import rospy
import sys

class CameraSelector:
    """
    Camera selection interface that matches the pbvs_pose_publisher style.
    Provides the same "[CAMERA SELECTION]" interface for consistency.
    """
    
    def __init__(self):
        self.available_cameras = []
        self.selected_camera = None
        
    def scan_cameras(self):
        """Scan for available cameras and test them"""
        rospy.loginfo("Scanning for available cameras...")
        self.available_cameras = []
        
        # Test camera indices 0-15 to find working cameras (same as pbvs_pose_publisher)
        for i in range(16):
            test_cap = cv2.VideoCapture(i)
            if test_cap.isOpened():
                ret, test_frame = test_cap.read()
                if ret and test_frame is not None:
                    # Get camera info if possible
                    width = int(test_cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                    height = int(test_cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                    fps = int(test_cap.get(cv2.CAP_PROP_FPS))
                    self.available_cameras.append({
                        'index': i,
                        'device': f'/dev/video{i}',
                        'resolution': f'{width}x{height}',
                        'fps': fps
                    })
                    rospy.loginfo(f"Found working camera at /dev/video{i} ({width}x{height} @ {fps}fps)")
                test_cap.release()
        
        return len(self.available_cameras) > 0
    
    def display_camera_selection(self):
        """Display camera selection menu (exact same format as pbvs_pose_publisher)"""
        if not self.available_cameras:
            rospy.logerr("No working cameras found!")
            return None
        
        # Display available cameras and let user choose (exact same format)
        print("\\n[CAMERA SELECTION]")
        print("Available cameras:")
        for i, cam in enumerate(self.available_cameras):
            print(f"  {i+1}. {cam['device']} - {cam['resolution']} @ {cam['fps']}fps")
        
        while True:
            try:
                choice = input(f"\\nSelect camera (1-{len(self.available_cameras)}) or 'q' to quit: ").strip()
                if choice.lower() == 'q':
                    rospy.loginfo("User quit camera selection")
                    return None
                
                choice_idx = int(choice) - 1
                if 0 <= choice_idx < len(self.available_cameras):
                    selected_camera = self.available_cameras[choice_idx]
                    rospy.loginfo(f"Selected camera {selected_camera['device']}")
                    self.selected_camera = selected_camera
                    return selected_camera
                else:
                    print(f"[ERROR]: Please enter a number between 1 and {len(self.available_cameras)}")
            except ValueError:
                print("[ERROR]: Please enter a valid number or 'q' to quit")
    
    def get_camera_info(self):
        """Return the selected camera information"""
        return self.selected_camera
    
    def get_launch_args(self):
        """Get launch file arguments for the selected camera"""
        if not self.selected_camera:
            return {}
        
        return {
            'video_device': self.selected_camera['device'],
            'camera_name': 'fryer_mid',  # Default name used in your system
            'camera_type': 'color',      # Default type for calibration
            'image_width': self.selected_camera['resolution'].split('x')[0],
            'image_height': self.selected_camera['resolution'].split('x')[1],
            'framerate': str(self.selected_camera['fps'])
        }

def main():
    """Standalone camera selection for testing"""
    rospy.init_node('camera_selector_test', anonymous=True)
    
    selector = CameraSelector()
    
    print("🔍 Camera Selection Tool")
    print("========================")
    print("This tool uses the same camera detection as pbvs_pose_publisher")
    
    if selector.scan_cameras():
        selected = selector.display_camera_selection()
        if selected:
            print(f"\\n✅ Selected: {selected['device']}")
            args = selector.get_launch_args()
            print("\\n🚀 Launch arguments:")
            for key, value in args.items():
                print(f"  {key}:={value}")
        else:
            print("\\n❌ No camera selected")
    else:
        print("\\n❌ No cameras found")

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print("\\n\\n👋 Interrupted by user")
    except Exception as e:
        print(f"\\n❌ Error: {e}")