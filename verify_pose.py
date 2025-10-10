#!/usr/bin/env python3

import rospy
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
import math

class PoseVerifier:
    def __init__(self):
        rospy.init_node('pose_verifier', anonymous=True)
        
        # TF2 buffer and listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Subscribe to aruco pose
        self.pose_sub = rospy.Subscribe('/aruco_pose', PoseStamped, self.pose_callback)
        
        # Publisher for transformed pose (in base_link frame)
        self.transformed_pose_pub = rospy.Publisher('/aruco_pose_base_link', PoseStamped, queue_size=10)
        
        rospy.loginfo("Pose Verifier started. Listening to /aruco_pose")
        
    def pose_callback(self, pose_msg):
        """Process received pose and verify it"""
        
        # Extract position and orientation
        pos = pose_msg.pose.position
        quat = pose_msg.pose.orientation
        
        # Calculate distance from camera
        distance = math.sqrt(pos.x**2 + pos.y**2 + pos.z**2)
        
        # Convert quaternion to Euler for display
        import tf.transformations as tf_trans
        euler = tf_trans.euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
        roll_deg = math.degrees(euler[0])
        pitch_deg = math.degrees(euler[1])
        yaw_deg = math.degrees(euler[2])
        
        rospy.loginfo("="*50)
        rospy.loginfo("ARUCO POSE RECEIVED:")
        rospy.loginfo(f"Frame: {pose_msg.header.frame_id}")
        rospy.loginfo(f"Position (m): X={pos.x:.4f}, Y={pos.y:.4f}, Z={pos.z:.4f}")
        rospy.loginfo(f"Distance: {distance:.4f}m")
        rospy.loginfo(f"Orientation (deg): Roll={roll_deg:.2f}, Pitch={pitch_deg:.2f}, Yaw={yaw_deg:.2f}")
        rospy.loginfo(f"Quaternion: X={quat.x:.4f}, Y={quat.y:.4f}, Z={quat.z:.4f}, W={quat.w:.4f}")
        
        # Try to transform pose to base_link frame
        try:
            if self.tf_buffer.can_transform('base_link', pose_msg.header.frame_id, 
                                           pose_msg.header.stamp, rospy.Duration(1.0)):
                
                # Transform pose to base_link
                transformed_pose = self.tf_buffer.transform(pose_msg, 'base_link')
                
                # Extract transformed position
                t_pos = transformed_pose.pose.position
                t_quat = transformed_pose.pose.orientation
                
                # Convert to Euler
                t_euler = tf_trans.euler_from_quaternion([t_quat.x, t_quat.y, t_quat.z, t_quat.w])
                t_roll_deg = math.degrees(t_euler[0])
                t_pitch_deg = math.degrees(t_euler[1])
                t_yaw_deg = math.degrees(t_euler[2])
                
                rospy.loginfo("TRANSFORMED TO BASE_LINK:")
                rospy.loginfo(f"Position (m): X={t_pos.x:.4f}, Y={t_pos.y:.4f}, Z={t_pos.z:.4f}")
                rospy.loginfo(f"Orientation (deg): Roll={t_roll_deg:.2f}, Pitch={t_pitch_deg:.2f}, Yaw={t_yaw_deg:.2f}")
                
                # Publish transformed pose
                self.transformed_pose_pub.publish(transformed_pose)
                
            else:
                rospy.logwarn("Cannot transform to base_link - no transform available")
                
        except Exception as e:
            rospy.logwarn(f"Transform error: {e}")
        
        rospy.loginfo("="*50)

def main():
    try:
        verifier = PoseVerifier()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Pose Verifier interrupted")

if __name__ == '__main__':
    main()