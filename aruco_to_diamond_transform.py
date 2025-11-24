#!/usr/bin/env python3
"""
ArUco to Diamond Transform Node

This script:
1. Subscribes to ArUco pose readings from the camera_frame
2. Transforms the ArUco pose to the diamond frame using the front_marker transformation
3. Publishes the diamond pose relative to the world frame using TF transformations

The transformation from diamond to front_marker is:
xyz=" -0.039 0.04705 0.267" rpy="0 -0.174533 0"

So the transformation from front_marker to diamond is the inverse:
xyz=" 0.039 -0.04705 -0.267" rpy="0 0.174533 0"
"""

import rospy
import tf2_ros
import tf2_geometry_msgs
import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3Stamped
from fiducial_msgs.msg import FiducialTransformArray
from tf.transformations import quaternion_from_euler, euler_from_quaternion, quaternion_multiply, quaternion_inverse
import math

class ArUcoToDiamondTransform:
    def __init__(self):
        # Initialize ROS node
        rospy.init_node('aruco_to_diamond_transform', anonymous=True)
        
        # TF2 buffer and listener for coordinate frame transformations
        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Publishers
        self.diamond_pose_pub = rospy.Publisher('/diamond_pose_world', PoseStamped, queue_size=10)
        self.diamond_pose_camera_pub = rospy.Publisher('/diamond_pose_camera', PoseStamped, queue_size=10)
        self.slot_pose_pub = rospy.Publisher('/fryer_slot_pose_world', PoseStamped, queue_size=10)
        self.position_error_pub = rospy.Publisher('/diamond_slot_position_error', Vector3Stamped, queue_size=10)
        self.orientation_error_pub = rospy.Publisher('/diamond_slot_orientation_error', Vector3Stamped, queue_size=10)
        
        # TF Broadcaster for publishing transforms
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        
        # Parameters
        self.camera_frame = rospy.get_param('~camera_frame', 'camera_frame')
        self.world_frame = rospy.get_param('~world_frame', 'world')
        self.aruco_topic = rospy.get_param('~aruco_topic', '/aruco_pose')
        self.diamond_frame_id = rospy.get_param('~diamond_frame_id', 'diamond')
        self.target_slot_frame = rospy.get_param('~target_slot_frame', 'fryer_3_right_slot')
        self.front_marker_id = rospy.get_param('~front_marker_id', 0)  # Default marker ID for front
        self.back_marker_id = rospy.get_param('~back_marker_id', 1)    # Default marker ID for back
        
        # Define transformations for both markers
        # Front marker: xyz=" -0.039 0.04705 0.267" rpy="0 -0.174533 0"
        # Back marker: Please provide the transformation - using placeholder for now
        
        self.marker_transforms = {
            'front': {
                'xyz': [0.039, -0.04705, -0.267],  # Inverse of front_marker transform
                'rpy': [0, 0.174533, 0],           # Inverse rotation
                'quat': quaternion_from_euler(0, 0.174533, 0)
            },
            'back': {
                # TODO: Replace with actual back marker transformation
                # Placeholder - assuming back marker is at a different position
                'xyz': [-0.039, -0.04705, -0.267],  # Example back marker transform
                'rpy': [0, 0.174533, math.pi],      # 180° yaw difference
                'quat': quaternion_from_euler(0, 0.174533, math.pi)
            }
        }
        
        # Map marker IDs to marker types
        self.marker_id_map = {
            self.front_marker_id: 'front',
            self.back_marker_id: 'back'
        }
        
        rospy.loginfo(f"ArUco to Diamond Transform Node initialized")
        rospy.loginfo(f"Camera frame: {self.camera_frame}")
        rospy.loginfo(f"World frame: {self.world_frame}")
        rospy.loginfo(f"Target slot frame: {self.target_slot_frame}")
        rospy.loginfo(f"ArUco topic: {self.aruco_topic}")
        rospy.loginfo(f"Front marker ID: {self.front_marker_id}")
        rospy.loginfo(f"Back marker ID: {self.back_marker_id}")
        rospy.loginfo(f"Front marker to diamond transform: {self.marker_transforms['front']['xyz']}")
        rospy.loginfo(f"Back marker to diamond transform: {self.marker_transforms['back']['xyz']}")
        
        # Subscribe to ArUco pose - use FiducialTransformArray to get marker IDs
        # This provides marker ID information needed to distinguish front/back markers
        self.fiducial_topic = rospy.get_param('~fiducial_topic', '/fiducial_transforms')
        self.fiducial_sub = rospy.Subscriber(self.fiducial_topic, FiducialTransformArray, self.fiducial_callback)
        
        # Also keep backward compatibility with PoseStamped (assumes front marker)
        self.aruco_sub = rospy.Subscriber(self.aruco_topic, PoseStamped, self.aruco_pose_callback)
        
    def transform_pose(self, input_pose, translation, quaternion):
        """
        Apply a transformation (translation + rotation) to a pose
        
        Args:
            input_pose: geometry_msgs/Pose
            translation: [x, y, z] translation
            quaternion: [x, y, z, w] quaternion rotation
            
        Returns:
            Transformed geometry_msgs/Pose
        """
        # Extract input pose quaternion
        input_quat = [
            input_pose.orientation.x,
            input_pose.orientation.y, 
            input_pose.orientation.z,
            input_pose.orientation.w
        ]
        
        # Apply rotation: q_result = q_transform * q_input
        result_quat = quaternion_multiply(quaternion, input_quat)
        
        # Apply translation in the rotated frame
        # Rotate translation by input quaternion first
        translation_rotated = self.rotate_vector_by_quaternion(translation, input_quat)
        
        # Create output pose
        output_pose = PoseStamped()
        output_pose.pose.position.x = input_pose.position.x + translation_rotated[0]
        output_pose.pose.position.y = input_pose.position.y + translation_rotated[1]
        output_pose.pose.position.z = input_pose.position.z + translation_rotated[2]
        
        output_pose.pose.orientation.x = result_quat[0]
        output_pose.pose.orientation.y = result_quat[1]
        output_pose.pose.orientation.z = result_quat[2]
        output_pose.pose.orientation.w = result_quat[3]
        
        return output_pose.pose
    
    def rotate_vector_by_quaternion(self, vector, quaternion):
        """
        Rotate a vector by a quaternion
        
        Args:
            vector: [x, y, z] vector to rotate
            quaternion: [x, y, z, w] quaternion
            
        Returns:
            Rotated [x, y, z] vector
        """
        # Convert vector to quaternion (w=0)
        vector_quat = [vector[0], vector[1], vector[2], 0.0]
        
        # q * v * q_inverse
        quat_conj = quaternion_inverse(quaternion)
        temp = quaternion_multiply(quaternion, vector_quat)
        result_quat = quaternion_multiply(temp, quat_conj)
        
        return [result_quat[0], result_quat[1], result_quat[2]]
    
    def compute_pose_error(self, current_pose, target_pose, timestamp):
        """
        Compute position and orientation error between current diamond pose and target slot pose
        
        Args:
            current_pose: geometry_msgs/Pose - Current diamond pose
            target_pose: geometry_msgs/Pose - Target slot pose  
            timestamp: rospy.Time - Timestamp for the error messages
            
        Returns:
            (position_error, orientation_error) as Vector3Stamped messages
        """
        # Position error (target - current)
        pos_error = Vector3Stamped()
        pos_error.header.stamp = timestamp
        pos_error.header.frame_id = self.world_frame
        pos_error.vector.x = target_pose.position.x - current_pose.position.x
        pos_error.vector.y = target_pose.position.y - current_pose.position.y
        pos_error.vector.z = target_pose.position.z - current_pose.position.z
        
        # Orientation error (difference in Euler angles)
        current_quat = [current_pose.orientation.x, current_pose.orientation.y, 
                       current_pose.orientation.z, current_pose.orientation.w]
        target_quat = [target_pose.orientation.x, target_pose.orientation.y,
                      target_pose.orientation.z, target_pose.orientation.w]
        
        # Convert to Euler angles
        current_euler = euler_from_quaternion(current_quat)
        target_euler = euler_from_quaternion(target_quat)
        
        # Compute angular differences (target - current)
        orient_error = Vector3Stamped()
        orient_error.header.stamp = timestamp
        orient_error.header.frame_id = self.world_frame
        orient_error.vector.x = target_euler[0] - current_euler[0]  # Roll error
        orient_error.vector.y = target_euler[1] - current_euler[1]  # Pitch error  
        orient_error.vector.z = target_euler[2] - current_euler[2]  # Yaw error
        
        # Normalize angles to [-pi, pi]
        orient_error.vector.x = math.atan2(math.sin(orient_error.vector.x), math.cos(orient_error.vector.x))
        orient_error.vector.y = math.atan2(math.sin(orient_error.vector.y), math.cos(orient_error.vector.y))
        orient_error.vector.z = math.atan2(math.sin(orient_error.vector.z), math.cos(orient_error.vector.z))
        
        return pos_error, orient_error
    
    def fiducial_callback(self, msg):
        """
        Callback for FiducialTransformArray messages (preferred - provides marker IDs)
        
        Args:
            msg: fiducial_msgs/FiducialTransformArray - Multiple marker poses with IDs
        """
        if len(msg.transforms) == 0:
            return
            
        for fiducial_transform in msg.transforms:
            marker_id = fiducial_transform.fiducial_id
            
            # Check if this is a marker we're interested in
            if marker_id not in self.marker_id_map:
                rospy.logwarn_throttle(10.0, f"Unknown marker ID {marker_id}, ignoring")
                continue
                
            marker_type = self.marker_id_map[marker_id]
            rospy.loginfo_throttle(5.0, f"Processing {marker_type} marker (ID: {marker_id})")
            
            # Convert FiducialTransform to Pose
            marker_pose = PoseStamped()
            marker_pose.header = msg.header
            marker_pose.pose.position.x = fiducial_transform.transform.translation.x
            marker_pose.pose.position.y = fiducial_transform.transform.translation.y
            marker_pose.pose.position.z = fiducial_transform.transform.translation.z
            marker_pose.pose.orientation = fiducial_transform.transform.rotation
            
            # Process this marker using the appropriate transformation
            self.process_marker(marker_pose, marker_type, marker_id)
    
    def process_marker(self, marker_pose_stamped, marker_type, marker_id):
        """
        Process a detected marker and compute diamond pose
        
        Args:
            marker_pose_stamped: PoseStamped of the marker
            marker_type: 'front' or 'back'
            marker_id: Integer marker ID for logging
        """
        try:
            # Get the appropriate transformation for this marker type
            transform_data = self.marker_transforms[marker_type]
            
            # Step 1: Transform marker pose to diamond pose in camera frame
            diamond_pose_camera = self.transform_pose(
                marker_pose_stamped.pose,
                transform_data['xyz'],
                transform_data['quat']
            )
            
            # Create PoseStamped for diamond in camera frame
            diamond_camera_stamped = PoseStamped()
            diamond_camera_stamped.header.stamp = marker_pose_stamped.header.stamp
            diamond_camera_stamped.header.frame_id = self.camera_frame
            diamond_camera_stamped.pose = diamond_pose_camera
            
            # Publish diamond pose in camera frame
            self.diamond_pose_camera_pub.publish(diamond_camera_stamped)
            
            # Step 2: Transform diamond pose from camera frame to world frame
            try:
                # Wait for transform from camera to world
                transform = self.tf_buffer.lookup_transform(
                    self.world_frame,
                    self.camera_frame,
                    marker_pose_stamped.header.stamp,
                    rospy.Duration(1.0)
                )
                
                # Transform the diamond pose to world frame
                diamond_world_stamped = tf2_geometry_msgs.do_transform_pose(
                    diamond_camera_stamped, transform
                )
                
                # Update frame_id
                diamond_world_stamped.header.frame_id = self.world_frame
                
                # Publish diamond pose in world frame
                self.diamond_pose_pub.publish(diamond_world_stamped)
                
                # Optionally publish TF transform for visualization
                self.publish_diamond_transform(diamond_world_stamped)
                
                # Step 3: Get target slot pose and compute errors
                self.compute_and_publish_errors(diamond_world_stamped, marker_id, marker_type)
                
                # Log success
                pos = diamond_world_stamped.pose.position
                rospy.loginfo_throttle(1.0, 
                    f"Diamond pose from {marker_type} marker (ID:{marker_id}): x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}")
                
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                    tf2_ros.ExtrapolationException) as e:
                rospy.logwarn_throttle(5.0, f"Failed to transform to world frame: {e}")
                
        except Exception as e:
            rospy.logerr(f"Error processing {marker_type} marker: {e}")
    
    def compute_and_publish_errors(self, diamond_world_stamped, marker_id, marker_type):
        """
        Compute and publish positioning errors relative to target slot
        """
        try:
            # Get transform from world to target slot
            slot_transform = self.tf_buffer.lookup_transform(
                self.world_frame,
                self.target_slot_frame,
                diamond_world_stamped.header.stamp,
                rospy.Duration(1.0)
            )
            
            # Convert transform to pose
            slot_pose = PoseStamped()
            slot_pose.header.stamp = diamond_world_stamped.header.stamp
            slot_pose.header.frame_id = self.world_frame
            slot_pose.pose.position.x = slot_transform.transform.translation.x
            slot_pose.pose.position.y = slot_transform.transform.translation.y
            slot_pose.pose.position.z = slot_transform.transform.translation.z
            slot_pose.pose.orientation = slot_transform.transform.rotation
            
            # Publish slot pose
            self.slot_pose_pub.publish(slot_pose)
            
            # Compute and publish errors
            pos_error, orient_error = self.compute_pose_error(
                diamond_world_stamped.pose, 
                slot_pose.pose, 
                diamond_world_stamped.header.stamp
            )
            
            self.position_error_pub.publish(pos_error)
            self.orientation_error_pub.publish(orient_error)
            
            # Log error information
            pos_mag = math.sqrt(pos_error.vector.x**2 + pos_error.vector.y**2 + pos_error.vector.z**2)
            orient_mag = math.sqrt(orient_error.vector.x**2 + orient_error.vector.y**2 + orient_error.vector.z**2)
            
            rospy.loginfo_throttle(2.0, 
                f"[{marker_type.upper()} ID:{marker_id}] Position error: {pos_mag*1000:.1f}mm | "
                f"Orientation error: {math.degrees(orient_mag):.1f}°")
                
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(10.0, f"Failed to get slot transform {self.target_slot_frame}: {e}")
    
    def aruco_pose_callback(self, msg):
        """
        Callback for ArUco pose messages
        
        Args:
            msg: geometry_msgs/PoseStamped - ArUco marker pose in camera frame
        """
        try:
            # Step 1: Transform ArUco pose to diamond pose in camera frame
            diamond_pose_camera = self.transform_pose(
                msg.pose, 
                self.marker_to_diamond_xyz, 
                self.marker_to_diamond_quat
            )
            
            # Create PoseStamped for diamond in camera frame
            diamond_camera_stamped = PoseStamped()
            diamond_camera_stamped.header.stamp = msg.header.stamp
            diamond_camera_stamped.header.frame_id = self.camera_frame
            diamond_camera_stamped.pose = diamond_pose_camera
            
            # Publish diamond pose in camera frame
            self.diamond_pose_camera_pub.publish(diamond_camera_stamped)
            
            # Step 2: Transform diamond pose from camera frame to world frame
            try:
                # Wait for transform from camera to world
                transform = self.tf_buffer.lookup_transform(
                    self.world_frame,
                    self.camera_frame,
                    msg.header.stamp,
                    rospy.Duration(1.0)
                )
                
                # Transform the diamond pose to world frame
                diamond_world_stamped = tf2_geometry_msgs.do_transform_pose(
                    diamond_camera_stamped, transform
                )
                
                # Update frame_id
                diamond_world_stamped.header.frame_id = self.world_frame
                
                # Publish diamond pose in world frame
                self.diamond_pose_pub.publish(diamond_world_stamped)
                
                # Optionally publish TF transform for visualization
                self.publish_diamond_transform(diamond_world_stamped)
                
                # Step 3: Get target slot pose and compute errors
                try:
                    # Get transform from world to target slot
                    slot_transform = self.tf_buffer.lookup_transform(
                        self.world_frame,
                        self.target_slot_frame,
                        msg.header.stamp,
                        rospy.Duration(1.0)
                    )
                    
                    # Convert transform to pose
                    slot_pose = PoseStamped()
                    slot_pose.header.stamp = msg.header.stamp
                    slot_pose.header.frame_id = self.world_frame
                    slot_pose.pose.position.x = slot_transform.transform.translation.x
                    slot_pose.pose.position.y = slot_transform.transform.translation.y
                    slot_pose.pose.position.z = slot_transform.transform.translation.z
                    slot_pose.pose.orientation = slot_transform.transform.rotation
                    
                    # Publish slot pose
                    self.slot_pose_pub.publish(slot_pose)
                    
                    # Compute and publish errors
                    pos_error, orient_error = self.compute_pose_error(
                        diamond_world_stamped.pose, 
                        slot_pose.pose, 
                        msg.header.stamp
                    )
                    
                    self.position_error_pub.publish(pos_error)
                    self.orientation_error_pub.publish(orient_error)
                    
                    # Log error information
                    pos_mag = math.sqrt(pos_error.vector.x**2 + pos_error.vector.y**2 + pos_error.vector.z**2)
                    orient_mag = math.sqrt(orient_error.vector.x**2 + orient_error.vector.y**2 + orient_error.vector.z**2)
                    
                    rospy.loginfo_throttle(2.0, 
                        f"Position error: {pos_mag*1000:.1f}mm | "
                        f"Orientation error: {math.degrees(orient_mag):.1f}°")
                    rospy.loginfo_throttle(5.0,
                        f"Pos error [mm]: x={pos_error.vector.x*1000:.1f}, "
                        f"y={pos_error.vector.y*1000:.1f}, z={pos_error.vector.z*1000:.1f}")
                    rospy.loginfo_throttle(5.0,
                        f"Orient error [°]: roll={math.degrees(orient_error.vector.x):.1f}, "
                        f"pitch={math.degrees(orient_error.vector.y):.1f}, yaw={math.degrees(orient_error.vector.z):.1f}")
                        
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                        tf2_ros.ExtrapolationException) as e:
                    rospy.logwarn_throttle(10.0, f"Failed to get slot transform {self.target_slot_frame}: {e}")
                
                # Log success
                pos = diamond_world_stamped.pose.position
                rospy.loginfo_throttle(1.0, 
                    f"Diamond pose in world: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}")
                
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                    tf2_ros.ExtrapolationException) as e:
                rospy.logwarn_throttle(5.0, f"Failed to transform to world frame: {e}")
                
        except Exception as e:
            rospy.logerr(f"Error in ArUco pose callback: {e}")
    
    def publish_diamond_transform(self, diamond_world_pose):
        """
        Publish TF transform for the diamond frame for visualization in RViz
        
        Args:
            diamond_world_pose: PoseStamped of diamond in world frame
        """
        transform = TransformStamped()
        transform.header = diamond_world_pose.header
        transform.child_frame_id = self.diamond_frame_id
        
        transform.transform.translation.x = diamond_world_pose.pose.position.x
        transform.transform.translation.y = diamond_world_pose.pose.position.y
        transform.transform.translation.z = diamond_world_pose.pose.position.z
        
        transform.transform.rotation = diamond_world_pose.pose.orientation
        
        self.tf_broadcaster.sendTransform(transform)

def main():
    try:
        # Create and run the transform node
        transform_node = ArUcoToDiamondTransform()
        
        rospy.loginfo("ArUco to Diamond Transform node running...")
        rospy.loginfo("Subscribed to: " + transform_node.aruco_topic)
        rospy.loginfo("Publishing diamond pose to: /diamond_pose_world and /diamond_pose_camera")
        rospy.loginfo("Broadcasting TF frame: " + transform_node.diamond_frame_id)
        
        # Spin
        rospy.spin()
        
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down ArUco to Diamond Transform node")

if __name__ == '__main__':
    main()