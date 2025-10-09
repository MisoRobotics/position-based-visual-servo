#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import PoseStamped
import tf.transformations as tf_trans
import math

class PoseSubscriber:
    def __init__(self):
        rospy.init_node('pose_subscriber', anonymous=True)
        
        # Subscribe to the pose topic
        self.pose_sub = rospy.Subscriber('/aruco_pose', PoseStamped, self.pose_callback)
        
        rospy.loginfo("Pose Subscriber initialized. Listening for ArUco poses...")
        
    def pose_callback(self, msg):
        """Callback function for pose messages"""
        # Extract position (convert back to mm for display)
        pos_x = msg.pose.position.x * 1000  # m to mm
        pos_y = msg.pose.position.y * 1000  # m to mm
        pos_z = msg.pose.position.z * 1000  # m to mm
        
        # Extract orientation quaternion
        quat = [
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w
        ]
        
        # Convert quaternion to Euler angles
        euler = tf_trans.euler_from_quaternion(quat)
        roll = math.degrees(euler[0])
        pitch = math.degrees(euler[1])
        yaw = math.degrees(euler[2])
        
        # Print the pose information
        rospy.loginfo(f"ArUco Pose - Position: ({pos_x:.1f}, {pos_y:.1f}, {pos_z:.1f})mm | "
                     f"Orientation: ({roll:.1f}, {pitch:.1f}, {yaw:.1f})deg")

def main():
    try:
        pose_subscriber = PoseSubscriber()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Pose Subscriber interrupted")

if __name__ == '__main__':
    main()