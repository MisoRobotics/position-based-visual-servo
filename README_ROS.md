# PBVS ROS Node

This ROS package provides a Position-Based Visual Servo node that detects ArUco markers and publishes their poses.

## Installation

1. **Copy this package to your catkin workspace:**
   ```bash
   cd ~/catkin_ws/src
   cp -r /home/flippy/position-based-visual-servo .
   ```

2. **Install dependencies:**
   ```bash
   sudo apt install ros-noetic-cv-bridge ros-noetic-tf
   pip3 install opencv-python numpy
   ```

3. **Build the package:**
   ```bash
   cd ~/catkin_ws
   catkin_make
   source devel/setup.bash
   ```

## Usage

### Running the Pose Publisher Node

1. **Start roscore:**
   ```bash
   roscore
   ```

2. **Run the PBVS pose publisher:**
   ```bash
   rosrun position_based_visual_servo pbvs_pose_publisher.py
   ```

   Or use the launch file:
   ```bash
   roslaunch position_based_visual_servo pbvs_pose_publisher.launch
   ```

### Subscribing to Pose Data

1. **Check available topics:**
   ```bash
   rostopic list
   ```

2. **Echo pose messages:**
   ```bash
   rostopic echo /aruco_pose
   ```

3. **Run the example subscriber:**
   ```bash
   rosrun position_based_visual_servo pose_subscriber_example.py
   ```

## Published Topics

- `/aruco_pose` (geometry_msgs/PoseStamped): The pose of detected ArUco markers
- `/camera_image` (sensor_msgs/Image): The camera image with detected markers visualized

## Message Format

The pose is published as `geometry_msgs/PoseStamped` with:
- **Position**: In meters (converted from millimeters)
- **Orientation**: As quaternion (converted from Euler angles)
- **Frame**: `camera_frame`

## Configuration

### Marker Size
Update the `MARKER_SIZE` variable in `pbvs_pose_publisher.py` to match your physical ArUco marker size in millimeters.

### Camera Calibration
Ensure you have the camera calibration file at `bin/camera_matrix.npz`. You can generate this using the original PBVS.py script or OpenCV calibration tools.

## Coordinate System

- **X-axis**: Red arrow (right)
- **Y-axis**: Green arrow (down) 
- **Z-axis**: Blue arrow (forward/into the scene)

## Example Usage in Other Nodes

```python
#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import PoseStamped

def pose_callback(msg):
    # Get position in meters
    x = msg.pose.position.x
    y = msg.pose.position.y  
    z = msg.pose.position.z
    
    # Get orientation as quaternion
    qx = msg.pose.orientation.x
    qy = msg.pose.orientation.y
    qz = msg.pose.orientation.z
    qw = msg.pose.orientation.w
    
    print(f"Marker at: ({x:.3f}, {y:.3f}, {z:.3f})m")

rospy.init_node('my_node')
sub = rospy.Subscriber('/aruco_pose', PoseStamped, pose_callback)
rospy.spin()
```

## Troubleshooting

1. **Camera not found**: Check camera indices in `init_camera()` method
2. **No pose published**: Ensure ArUco markers are visible and properly sized
3. **Inaccurate poses**: Verify camera calibration and marker size settings