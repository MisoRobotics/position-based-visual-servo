# Position-Based Visual Servo with RealSense and ROS

This package provides ArUco marker detection with pose estimation using Intel RealSense depth cameras and publishes the results to ROS topics.

## Features

- **Enhanced Mode**: Combines traditional solvePnP pose estimation with RealSense depth information for improved accuracy
- **Depth-Only Mode**: Uses only depth information for position estimation (orientation estimation is limited)
- **Multiple ROS Message Types**: Publishes to geometry_msgs/PoseStamped, geometry_msgs/TransformStamped, and fiducial_msgs/FiducialTransformArray
- **Real-time Publishing**: Configurable publishing rate with ROS integration

## Dependencies

### System Dependencies
```bash
sudo apt-get install python3-opencv python3-numpy python3-matplotlib
```

### Python Dependencies
```bash
pip3 install pyrealsense2 opencv-python numpy matplotlib
```

### ROS Dependencies
```bash
sudo apt-get install ros-noetic-geometry-msgs ros-noetic-fiducial-msgs ros-noetic-tf
```

## Usage

### Method 1: Direct Python Script

**Enhanced Mode (Recommended):**
```bash
# Using RealSense with enhanced pose estimation
python3 PBVS_realsense_ros.py --use_realsense --topic_name /aruco_pose --frame_id camera_optical_frame

# With custom marker size
python3 PBVS_realsense_ros.py --use_realsense --marker_size 75.0 --publish_rate 15.0
```

**Depth-Only Mode:**
```bash
# Using only depth information (no solvePnP)
python3 PBVS_realsense_ros.py --use_realsense --depth_only --topic_name /aruco_depth_pose
```

### Method 2: ROS Launch File

```bash
# Enhanced mode with RealSense
roslaunch position_based_visual_servo aruco_pose_publisher.launch use_realsense:=true

# Depth-only mode
roslaunch position_based_visual_servo aruco_pose_publisher.launch use_realsense:=true depth_only:=true

# Custom parameters
roslaunch position_based_visual_servo aruco_pose_publisher.launch \
  use_realsense:=true \
  marker_size:=75.0 \
  publish_rate:=15.0 \
  frame_id:=camera_link
```

### Method 3: ROS Run

```bash
# Start ROS core
roscore &

# Run the node
rosrun position_based_visual_servo PBVS_realsense_ros.py --use_realsense
```

## Published Topics

### `/aruco_pose` (geometry_msgs/PoseStamped)
- Position and orientation of detected ArUco markers
- Position in meters, orientation as quaternion
- Most common format for robotics applications

### `/aruco_pose_transform` (geometry_msgs/TransformStamped)
- Transform from camera frame to marker frame
- Useful for TF tree integration
- Child frame: `aruco_marker_{id}`

### `/fiducial_transforms` (fiducial_msgs/FiducialTransformArray)
- Compatible with existing fiducial detection packages
- Includes additional metadata (image error, object error, marker area)
- Array format supports multiple markers

## Command Line Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `--use_realsense` | False | Use RealSense depth camera |
| `--depth_only` | False | Use depth-only positioning (no solvePnP) |
| `--show_gui` | False | Show GUI information overlay |
| `--show_charts` | False | Show real-time pose charts |
| `--topic_name` | `/aruco_pose` | ROS topic name for pose publishing |
| `--frame_id` | `camera_optical_frame` | Frame ID for published poses |
| `--marker_size` | 50.0 | ArUco marker size in mm |
| `--publish_rate` | 30.0 | ROS publishing rate in Hz |

## Coordinate Systems

### Enhanced Mode
- **Position**: Camera coordinates (X=right, Y=up, Z=backward) with depth-enhanced accuracy
- **Orientation**: Full 6DOF from solvePnP analysis of marker geometry
- **Units**: Position in meters, orientation as quaternion

### Depth-Only Mode  
- **Position**: From RealSense depth at marker center
- **Orientation**: Limited - assumes marker parallel to camera (roll=pitch=yaw=0°)
- **Units**: Position in meters, orientation as quaternion

## Example Subscriber

```python
#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PoseStamped

def pose_callback(msg):
    print(f"Marker position: x={msg.pose.position.x:.3f}, "
          f"y={msg.pose.position.y:.3f}, z={msg.pose.position.z:.3f}")
    print(f"Marker orientation: x={msg.pose.orientation.x:.3f}, "
          f"y={msg.pose.orientation.y:.3f}, z={msg.pose.orientation.z:.3f}, "
          f"w={msg.pose.orientation.w:.3f}")

rospy.init_node('aruco_pose_subscriber')
rospy.Subscriber('/aruco_pose', PoseStamped, pose_callback)
rospy.spin()
```

## Troubleshooting

### Camera Issues
- **RealSense not detected**: Check USB connection and install librealsense2
- **Frame timeout**: Try lower frame rate (`--publish_rate 15.0`)
- **Permission denied**: Add user to dialout group: `sudo usermod -a -G dialout $USER`

### ROS Issues
- **Topic not published**: Check `rostopic list` and node status with `rosnode list`
- **Transform errors**: Verify frame_id matches your robot's TF tree
- **Message import errors**: Install missing ROS packages (geometry_msgs, fiducial_msgs)

### Performance Optimization
- Lower publish rate for better stability: `--publish_rate 15.0`
- Use depth-only mode if orientation is not critical: `--depth_only`
- Optimize marker size parameter for your specific markers: `--marker_size X.X`

## Integration with Existing Systems

This package is designed to be compatible with:
- **fiducial_slam**: Uses same fiducial_msgs/FiducialTransformArray format
- **ar_track_alvar**: Similar PoseStamped output format
- **apriltag_ros**: Compatible message structure
- **TF tree**: Publishes TransformStamped for easy integration

The enhanced mode provides the best accuracy by combining traditional computer vision techniques with depth sensor data, making it suitable for precision robotics applications.