#!/usr/bin/env python3

import rospy
import tf2_ros
import tf2_geometry_msgs
import tf.transformations as tf_trans
import numpy as np
from geometry_msgs.msg import PoseStamped, TransformStamped, Pose
from gazebo_msgs.srv import SpawnModel, DeleteModel
from std_msgs.msg import String
import os
import rospkg
import subprocess
import signal
import sys

# Add the path to miso_behaviors
sys.path.append('/home/flippy/flippy3_core/src/grillbot/miso_behaviors/src')
from miso_behaviors.behavior_creator import BehaviorCreator
from miso_behaviors.behavior_creator_utils import FryerSlot

class BasketSpawner:
    def __init__(self):
        rospy.init_node('basket_spawner', anonymous=True)
        
        # TF2 buffer and listener for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Initialize BehaviorCreator to get fryer tool slot poses
        # Load environment for BehaviorCreator
        env = BehaviorCreator.load_environment()
        self.behavior_creator = BehaviorCreator(
            env=env,
            preview=False,
            no_basket=False,
            plan_only=True,  # We only need poses, not planning/execution
            use_offsets=True,  # Apply offsets for comparison
            apply_random_offset=False,
            obj_timeout=None,
            ignore_vision=True
        )
        
        # Subscribe to the ArUco pose topic
        self.pose_sub = rospy.Subscriber('/pbvs/aruco_pose', PoseStamped, self.pose_callback)
        
        # Gazebo services
        # rospy.wait_for_service('/gazebo/spawn_sdf_model')
        # rospy.wait_for_service('/gazebo/delete_model')
        # self.spawn_model = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        # self.delete_model = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
        
        # Configuration
        self.basket_model_name = "aruco_basket"
        self.basket_spawned = False
        self.last_pose_time = rospy.Time.now()
        self.pose_timeout = rospy.Duration(2.0)  # Remove basket if no pose for 2 seconds
        self.aruco_marker_visible = False  # Track if ArUco marker is currently visible
        
        # Pre-calculate all fryer hanger tool slot poses (they don't change during runtime)
        self.fryer_tool_slot_poses = {}  # Initialize empty dict first to ensure attribute exists
        
        try:
            # Focus only on fryer_3_right_slot
            fryer_configs = [
                (3, FryerSlot.RIGHT)
            ]
            
            for fryer_id, slot in fryer_configs:
                try:
                    pose = self.behavior_creator.get_fryer_slot(
                        fryer_id=fryer_id,
                        slot=slot,
                        basket=None,
                        apply_offset=True  # Apply offsets for comparison
                    )
                    rospy.logwarn(pose)
                    self.fryer_tool_slot_poses[(fryer_id, slot)] = pose
                    rospy.loginfo(f"Cached pose for fryer_{fryer_id}_slot_{slot}")
                except Exception as e:
                    rospy.logwarn(f"Could not get pose for fryer_{fryer_id}_slot_{slot}: {e}")

            rospy.loginfo(f"Cached {len(self.fryer_tool_slot_poses)} fryer tool slot poses (focusing on fryer_3_right_slot)")
            
        except Exception as e:
            rospy.logerr(f"Error initializing fryer tool slot poses: {e}")
            rospy.logwarn("Continuing with empty fryer_tool_slot_poses dict")
        
        # Load basket model SDF
        self.basket_sdf = self.load_basket_model()
        
        # Timer to check for pose timeout
        self.timer = rospy.Timer(rospy.Duration(0.5), self.check_pose_timeout)
        
        rospy.loginfo("Basket Spawner initialized. Listening for ArUco poses...")
        
    def load_basket_model(self):
        """Load the basket SDF model definition"""
        # Simple basket model SDF - you can replace this with a more detailed model
        basket_sdf = """<?xml version="1.0" ?>
<sdf version="1.4">
  <model name="basket">
    <static>true</static>
    <link name="basket_link">
      <collision name="basket_collision">
        <geometry>
          <box>
            <size>0.3 0.2 0.15</size>
          </box>
        </geometry>
      </collision>
      <visual name="basket_visual">
        <geometry>
          <box>
            <size>0.3 0.2 0.15</size>
          </box>
        </geometry>
        <material>
          <ambient>0.8 0.5 0.2 1</ambient>
          <diffuse>0.8 0.5 0.2 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
        </material>
      </visual>
      <!-- ArUco marker on top of basket -->
      <visual name="aruco_marker">
        <pose>0 0 0.08 0 0 0</pose>
        <geometry>
          <box>
            <size>0.0215 0.0215 0.001</size>
          </box>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""
        return basket_sdf
    
    def pose_callback(self, msg):
        """Callback function for ArUco pose messages"""
        self.last_pose_time = rospy.Time.now()
        self.aruco_marker_visible = True  # Mark that ArUco marker is currently visible
        
        # Debug: Print the frame_id being published
        rospy.loginfo_throttle(2.0, f"Received ArUco pose in frame: {msg.header.frame_id}")
        
        # Calculate offset between observed and expected marker poses
        self.calculate_marker_offset(msg)
    
    def apply_front_marker_transform(self, fryer_slot_pose):
        """Apply the front_marker transform to convert fryer slot pose to marker pose"""
        # Front marker transform from center of diamond
        marker_translation = [0.096, 0, -0.014755]  # x, y, z in meters
        marker_rotation_rpy = [0, -0.174533, 0]  # roll, pitch, yaw in radians (-10 degrees pitch)
        
        # Convert RPY to quaternion
        marker_quat = tf_trans.quaternion_from_euler(
            marker_rotation_rpy[0], 
            marker_rotation_rpy[1], 
            marker_rotation_rpy[2]
        )
        
        # Create transformation matrix for the front marker offset
        marker_transform_matrix = tf_trans.quaternion_matrix(marker_quat)
        marker_transform_matrix[0:3, 3] = marker_translation
        
        # Convert fryer slot pose to transformation matrix
        slot_quat = [
            fryer_slot_pose.orientation.x,
            fryer_slot_pose.orientation.y, 
            fryer_slot_pose.orientation.z,
            fryer_slot_pose.orientation.w
        ]
        slot_translation = [
            fryer_slot_pose.position.x,
            fryer_slot_pose.position.y,
            fryer_slot_pose.position.z
        ]
        # rospy.logwarn(slot_translation)
        
        slot_transform_matrix = tf_trans.quaternion_matrix(slot_quat)
        slot_transform_matrix[0:3, 3] = slot_translation
        
        # Apply the front marker transform: result = slot_transform * marker_transform
        result_transform_matrix = np.dot(slot_transform_matrix, marker_transform_matrix)
        
        # Extract position and orientation from result
        result_translation = result_transform_matrix[0:3, 3]
        result_quat = tf_trans.quaternion_from_matrix(result_transform_matrix)
        
        # Create the transformed pose
        marker_pose = Pose()
        marker_pose.position.x = result_translation[0]
        marker_pose.position.y = result_translation[1] 
        marker_pose.position.z = result_translation[2]
        marker_pose.orientation.x = result_quat[0]
        marker_pose.orientation.y = result_quat[1]
        marker_pose.orientation.z = result_quat[2]
        marker_pose.orientation.w = result_quat[3]

        # rospy.logwarn(marker_pose)
        
        return marker_pose
    
    def calculate_marker_offset(self, observed_pose):
        """Calculate offset between observed marker pose and expected tool slot poses"""
        # Only calculate offset if ArUco marker is currently visible
        if not self.aruco_marker_visible:
            return
        
        # Check if fryer tool slot poses are available
        if not hasattr(self, 'fryer_tool_slot_poses') or not self.fryer_tool_slot_poses:
            rospy.logwarn_throttle(10.0, "No fryer tool slot poses available for comparison")
            return
            
        try:
            # Transform observed pose to world frame for comparison
            world_frame = "base_link"  # or "world" depending on your setup
            
            if not self.tf_buffer.can_transform(world_frame, observed_pose.header.frame_id, rospy.Time(0), rospy.Duration(1.0)):
                rospy.logwarn_throttle(5.0, f"Cannot transform observed pose from {observed_pose.header.frame_id} to {world_frame}")
                return
            
            # Transform observed pose to world frame
            transform_to_world = self.tf_buffer.lookup_transform(world_frame, observed_pose.header.frame_id, rospy.Time(0))
            observed_pose_world = tf2_geometry_msgs.do_transform_pose(observed_pose, transform_to_world)
            
            # DEBUG: Log the transformation details
            rospy.loginfo_throttle(5.0, 
                f"DEBUG - Transform chain details:\\n"
                f"  Original observed pose ({observed_pose.header.frame_id}):\\n"
                f"    Position: ({observed_pose.pose.position.x:.3f}, {observed_pose.pose.position.y:.3f}, {observed_pose.pose.position.z:.3f})\\n"
                f"  Transformed to {world_frame}:\\n"
                f"    Position: ({observed_pose_world.pose.position.x:.3f}, {observed_pose_world.pose.position.y:.3f}, {observed_pose_world.pose.position.z:.3f})\\n"
                f"  Transform from {observed_pose.header.frame_id} to {world_frame}:\\n"
                f"    Translation: ({transform_to_world.transform.translation.x:.3f}, {transform_to_world.transform.translation.y:.3f}, {transform_to_world.transform.translation.z:.3f})")
            
            # Find the closest tool slot frame using pre-calculated poses
            min_distance = float('inf')
            closest_slot_info = None
            
            for (fryer_id, slot), expected_pose in self.fryer_tool_slot_poses.items():
                try:
                    # Transform the fryer slot pose to the front marker pose for distance calculation
                    expected_marker_pose = self.apply_front_marker_transform(expected_pose)
                    
                    # Calculate distance between observed and expected marker positions
                    dx = observed_pose_world.pose.position.x - expected_marker_pose.position.x
                    dy = observed_pose_world.pose.position.y - expected_marker_pose.position.y
                    dz = observed_pose_world.pose.position.z - expected_marker_pose.position.z
                    distance = (dx**2 + dy**2 + dz**2)**0.5
                    
                    if distance < min_distance:
                        min_distance = distance
                        closest_slot_info = {
                            'fryer_id': fryer_id,
                            'slot': slot,
                            'pose': expected_pose,
                            'marker_pose': expected_marker_pose,
                            'distance': distance
                        }
                        
                except Exception as e:
                    rospy.logwarn(f"Could not calculate distance for fryer_{fryer_id}_{slot}_slot: {e}")
                    continue
            
            if closest_slot_info:
                # Calculate offset in FRYER_SLOT frame instead of marker frame
                expected_slot_pose = closest_slot_info['pose']
                
                # To get offset in fryer_slot frame, we need to:
                # 1. Convert observed marker pose back to equivalent slot pose
                # 2. Compare with expected slot pose
                
                # Step 1: Convert observed marker pose to equivalent slot pose
                # This is the inverse of apply_front_marker_transform()
                observed_slot_pose = self.inverse_front_marker_transform(observed_pose_world.pose)
                
                # DEBUG: Verify the transform round-trip
                test_marker_pose = self.apply_front_marker_transform(expected_slot_pose)
                test_slot_pose_back = self.inverse_front_marker_transform(test_marker_pose)
                
                rospy.loginfo_throttle(5.0, 
                    f"DEBUG - Transform round-trip verification:\\n"
                    f"  Original expected slot pose: ({expected_slot_pose.position.x:.3f}, {expected_slot_pose.position.y:.3f}, {expected_slot_pose.position.z:.3f})\\n"
                    f"  After forward transform:     ({test_marker_pose.position.x:.3f}, {test_marker_pose.position.y:.3f}, {test_marker_pose.position.z:.3f})\\n"
                    f"  After inverse transform:     ({test_slot_pose_back.position.x:.3f}, {test_slot_pose_back.position.y:.3f}, {test_slot_pose_back.position.z:.3f})\\n"
                    f"  Round-trip error: ({abs(expected_slot_pose.position.x - test_slot_pose_back.position.x):.6f}, "
                    f"{abs(expected_slot_pose.position.y - test_slot_pose_back.position.y):.6f}, "
                    f"{abs(expected_slot_pose.position.z - test_slot_pose_back.position.z):.6f})m")
                
                rospy.loginfo_throttle(5.0, 
                    f"DEBUG - Pose comparison details:\\n"
                    f"  Expected slot pose:   ({expected_slot_pose.position.x:.3f}, {expected_slot_pose.position.y:.3f}, {expected_slot_pose.position.z:.3f})\\n"
                    f"  Observed slot pose:   ({observed_slot_pose.position.x:.3f}, {observed_slot_pose.position.y:.3f}, {observed_slot_pose.position.z:.3f})\\n"
                    f"  Observed marker pose: ({observed_pose_world.pose.position.x:.3f}, {observed_pose_world.pose.position.y:.3f}, {observed_pose_world.pose.position.z:.3f})\\n"
                    f"  Expected marker pose: ({closest_slot_info['marker_pose'].position.x:.3f}, {closest_slot_info['marker_pose'].position.y:.3f}, {closest_slot_info['marker_pose'].position.z:.3f})")
                
                # Step 2: Calculate offset in fryer_slot frame coordinates
                slot_offset_x = observed_slot_pose.position.x - expected_slot_pose.position.x
                slot_offset_y = observed_slot_pose.position.y - expected_slot_pose.position.y
                slot_offset_z = observed_slot_pose.position.z - expected_slot_pose.position.z
                slot_offset_magnitude = (slot_offset_x**2 + slot_offset_y**2 + slot_offset_z**2)**0.5
                
                # Also calculate the previous marker frame offset for comparison
                expected_marker_pose = closest_slot_info['marker_pose']
                marker_offset_x = observed_pose_world.pose.position.x - expected_marker_pose.position.x
                marker_offset_y = observed_pose_world.pose.position.y - expected_marker_pose.position.y
                marker_offset_z = observed_pose_world.pose.position.z - expected_marker_pose.position.z
                marker_offset_magnitude = (marker_offset_x**2 + marker_offset_y**2 + marker_offset_z**2)**0.5
                
                slot_name = f"fryer_{closest_slot_info['fryer_id']}_{closest_slot_info['slot']}_slot"
                rospy.loginfo_throttle(2.0, 
                    f"Basket offset analysis for {slot_name}:\\n"
                    f"  FRYER_SLOT frame offset: ({slot_offset_x:.3f}, {slot_offset_y:.3f}, {slot_offset_z:.3f})m, magnitude: {slot_offset_magnitude:.3f}m\\n"
                    f"  MARKER frame offset:     ({marker_offset_x:.3f}, {marker_offset_y:.3f}, {marker_offset_z:.3f})m, magnitude: {marker_offset_magnitude:.3f}m\\n"
                    f"  Note: FRYER_SLOT frame offset shows basket position error relative to slot center")
                
        except Exception as e:
            rospy.logwarn(f"Error calculating marker offset: {e}")
    
    def inverse_front_marker_transform(self, marker_pose_world):
        """Convert marker pose back to equivalent slot pose (inverse of apply_front_marker_transform)"""
        # Front marker transform from center of diamond
        marker_translation = [0.096, 0, -0.014755]  # x, y, z in meters
        marker_rotation_rpy = [0, -0.174533, 0]  # roll, pitch, yaw in radians (-10 degrees pitch)
        
        # Convert RPY to quaternion
        marker_quat = tf_trans.quaternion_from_euler(
            marker_rotation_rpy[0], 
            marker_rotation_rpy[1], 
            marker_rotation_rpy[2]
        )
        
        # Create transformation matrix for the front marker offset
        marker_transform_matrix = tf_trans.quaternion_matrix(marker_quat)
        marker_transform_matrix[0:3, 3] = marker_translation
        
        # Convert marker pose to transformation matrix
        marker_quat_world = [
            marker_pose_world.orientation.x,
            marker_pose_world.orientation.y, 
            marker_pose_world.orientation.z,
            marker_pose_world.orientation.w
        ]
        marker_translation_world = [
            marker_pose_world.position.x,
            marker_pose_world.position.y,
            marker_pose_world.position.z
        ]
        
        marker_transform_world = tf_trans.quaternion_matrix(marker_quat_world)
        marker_transform_world[0:3, 3] = marker_translation_world
        
        # Apply inverse transform: slot_transform = marker_transform_world * inverse(marker_transform)
        marker_transform_inv = np.linalg.inv(marker_transform_matrix)
        slot_transform_matrix = np.dot(marker_transform_world, marker_transform_inv)
        
        # Extract position and orientation from result
        slot_translation = slot_transform_matrix[0:3, 3]
        slot_quat = tf_trans.quaternion_from_matrix(slot_transform_matrix)
        
        # Create the transformed pose
        slot_pose = Pose()
        slot_pose.position.x = slot_translation[0]
        slot_pose.position.y = slot_translation[1] 
        slot_pose.position.z = slot_translation[2]
        slot_pose.orientation.x = slot_quat[0]
        slot_pose.orientation.y = slot_quat[1]
        slot_pose.orientation.z = slot_quat[2]
        slot_pose.orientation.w = slot_quat[3]
        
        return slot_pose
    
    def check_pose_timeout(self, event):
        """Check if poses are still being received"""
        time_since_last_pose = rospy.Time.now() - self.last_pose_time
        if time_since_last_pose > self.pose_timeout:
            if self.aruco_marker_visible:
                rospy.loginfo("ArUco marker no longer visible - stopping offset calculations")
                self.aruco_marker_visible = False
            rospy.loginfo_throttle(10.0, "No ArUco marker detected recently")
    
    def cleanup(self):
        """Cleanup on shutdown"""
        rospy.loginfo("Marker offset analyzer shutting down")

def main():
    try:
        basket_spawner = BasketSpawner()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("Basket Spawner interrupted")
    except Exception as e:
        rospy.logerr(f"Error in Basket Spawner: {e}")
    finally:
        if 'basket_spawner' in locals():
            basket_spawner.cleanup()

if __name__ == '__main__':
    main()