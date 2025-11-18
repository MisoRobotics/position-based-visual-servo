#!/usr/bin/env python3
"""
Test subscriber for ArUco pose messages
This script listens to the published pose topics and prints the received data
"""

import rospy
from geometry_msgs.msg import PoseStamped, TransformStamped
from fiducial_msgs.msg import FiducialTransformArray
import tf.transformations as tf_trans
import math

class ArUcoPoseSubscriber:
    def __init__(self):
        rospy.init_node('aruco_pose_test_subscriber', anonymous=True)
        
        # Subscribe to all pose topics
        self.pose_sub = rospy.Subscriber('/aruco_pose', PoseStamped, self.pose_callback)
        self.transform_sub = rospy.Subscriber('/aruco_pose_transform', TransformStamped, self.transform_callback)
        self.fiducial_sub = rospy.Subscriber('/fiducial_transforms', FiducialTransformArray, self.fiducial_callback)
        
        rospy.loginfo("ArUco pose test subscriber initialized")
        rospy.loginfo("Listening for pose messages on:")
        rospy.loginfo("  - /aruco_pose (geometry_msgs/PoseStamped)")
        rospy.loginfo("  - /aruco_pose_transform (geometry_msgs/TransformStamped)")  
        rospy.loginfo("  - /fiducial_transforms (fiducial_msgs/FiducialTransformArray)")
        
    def pose_callback(self, msg):
        """Handle PoseStamped messages"""
        pos = msg.pose.position
        orient = msg.pose.orientation
        
        # Convert quaternion to Euler angles
        quat = [orient.x, orient.y, orient.z, orient.w]
        roll, pitch, yaw = tf_trans.euler_from_quaternion(quat)
        
        rospy.loginfo("="*60)
        rospy.loginfo("POSE MESSAGE RECEIVED")
        rospy.loginfo(f"Frame ID: {msg.header.frame_id}")
        rospy.loginfo(f"Timestamp: {msg.header.stamp}")
        rospy.loginfo(f"Position (m): x={pos.x:.4f}, y={pos.y:.4f}, z={pos.z:.4f}")
        rospy.loginfo(f"Orientation (quat): x={orient.x:.4f}, y={orient.y:.4f}, z={orient.z:.4f}, w={orient.w:.4f}")
        rospy.loginfo(f"Orientation (deg): roll={math.degrees(roll):.2f}, pitch={math.degrees(pitch):.2f}, yaw={math.degrees(yaw):.2f}")
        
    def transform_callback(self, msg):
        """Handle TransformStamped messages"""
        trans = msg.transform.translation
        rot = msg.transform.rotation
        
        # Convert quaternion to Euler angles
        quat = [rot.x, rot.y, rot.z, rot.w]
        roll, pitch, yaw = tf_trans.euler_from_quaternion(quat)
        
        rospy.loginfo("="*60)
        rospy.loginfo("TRANSFORM MESSAGE RECEIVED")
        rospy.loginfo(f"Parent Frame: {msg.header.frame_id}")
        rospy.loginfo(f"Child Frame: {msg.child_frame_id}")
        rospy.loginfo(f"Timestamp: {msg.header.stamp}")
        rospy.loginfo(f"Translation (m): x={trans.x:.4f}, y={trans.y:.4f}, z={trans.z:.4f}")
        rospy.loginfo(f"Rotation (quat): x={rot.x:.4f}, y={rot.y:.4f}, z={rot.z:.4f}, w={rot.w:.4f}")
        rospy.loginfo(f"Rotation (deg): roll={math.degrees(roll):.2f}, pitch={math.degrees(pitch):.2f}, yaw={math.degrees(yaw):.2f}")
        
    def fiducial_callback(self, msg):
        """Handle FiducialTransformArray messages"""
        rospy.loginfo("="*60)
        rospy.loginfo("FIDUCIAL ARRAY MESSAGE RECEIVED")
        rospy.loginfo(f"Frame ID: {msg.header.frame_id}")
        rospy.loginfo(f"Timestamp: {msg.header.stamp}")
        rospy.loginfo(f"Image Sequence: {msg.image_seq}")
        rospy.loginfo(f"Number of transforms: {len(msg.transforms)}")
        
        for i, transform in enumerate(msg.transforms):
            trans = transform.transform.translation
            rot = transform.transform.rotation
            
            # Convert quaternion to Euler angles
            quat = [rot.x, rot.y, rot.z, rot.w]
            roll, pitch, yaw = tf_trans.euler_from_quaternion(quat)
            
            rospy.loginfo(f"  Transform {i}:")
            rospy.loginfo(f"    Fiducial ID: {transform.fiducial_id}")
            rospy.loginfo(f"    Translation (m): x={trans.x:.4f}, y={trans.y:.4f}, z={trans.z:.4f}")
            rospy.loginfo(f"    Rotation (deg): roll={math.degrees(roll):.2f}, pitch={math.degrees(pitch):.2f}, yaw={math.degrees(yaw):.2f}")
            rospy.loginfo(f"    Image Error: {transform.image_error:.4f}")
            rospy.loginfo(f"    Object Error: {transform.object_error:.4f}")
            rospy.loginfo(f"    Marker Area: {transform.fiducial_area:.2f}")
            rospy.loginfo(f"    Marker IDs: {transform.marker_ids}")

def main():
    try:
        subscriber = ArUcoPoseSubscriber()
        rospy.spin()
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down ArUco pose test subscriber")

if __name__ == '__main__':
    main()