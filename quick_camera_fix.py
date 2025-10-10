#!/usr/bin/env python3

"""
Quick Camera Calibration Fix
This script will give you reasonable camera calibration values immediately
"""

def calculate_reasonable_camera_offset():
    """Calculate a reasonable camera offset based on typical mounting"""
    
    print("🎯 QUICK CAMERA CALIBRATION SOLUTION")
    print("="*50)
    
    # Based on the massive values you got, let's use reasonable estimates
    # for a camera mounted on a gripper looking at fryers
    
    # Typical camera mounting on gripper:
    # - Forward: 5-15cm in front of gripper
    # - Side: 0-5cm to the side  
    # - Up/Down: 5-10cm above/below gripper
    # - Rotation: Looking down towards fryers
    
    # Reasonable estimates for your setup
    camera_offset_x = 0.10   # 10cm forward from gripper
    camera_offset_y = 0.02   # 2cm to the right
    camera_offset_z = -0.05  # 5cm below gripper (looking down)
    
    # Rotation: Camera looking down at fryers
    roll = 3.14159   # 180° around X (flip camera to look down)
    pitch = 0.0      # No pitch rotation
    yaw = 0.0        # No yaw rotation
    
    print(f"Estimated camera position relative to gripper:")
    print(f"  Translation: [{camera_offset_x:.3f}, {camera_offset_y:.3f}, {camera_offset_z:.3f}] meters")
    print(f"  Rotation:    [{roll:.3f}, {pitch:.3f}, {yaw:.3f}] radians")
    print(f"  Rotation:    [180°, 0°, 0°] degrees")
    
    # Format for URDF
    urdf_line = f'<origin xyz="{camera_offset_x:.6f} {camera_offset_y:.6f} {camera_offset_z:.6f}" rpy="{roll:.6f} {pitch:.6f} {yaw:.6f}" />'
    
    print("\\n" + "="*50)
    print("📋 URDF FORMAT (copy this to your URDF):")
    print(urdf_line)
    
    print("\\n🔄 STATIC TRANSFORM PUBLISHER:")
    print(f"rosrun tf static_transform_publisher {camera_offset_x:.6f} {camera_offset_y:.6f} {camera_offset_z:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f} tool_gripper_tool0 camera_frame 100")
    
    print("\\n✨ NEXT STEPS:")
    print("1. Replace line 72 in your URDF with the line above")
    print("2. Rebuild: catkin build chippy_description") 
    print("3. Test with normal operation:")
    print("   roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch")
    print("4. Check if the offsets are smaller - if so, this approach works!")
    print("5. Fine-tune the values if needed based on actual performance")
    
    print("\\n🎯 This should give you MUCH better results than those huge numbers!")
    print("="*50)

if __name__ == "__main__":
    calculate_reasonable_camera_offset()