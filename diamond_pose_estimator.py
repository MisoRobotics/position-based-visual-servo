#!/usr/bin/env python3
"""
Diamond Pose Estimator Node

This node subscribes to ArUco marker poses and calculates the diamond pose
based on observed front markers (50's) and back markers (80's).

Transform relationships:
- Diamond to front marker: xyz="0.096 0 -0.015" rpy="0 -0.174533 0"
- Diamond to back marker:  xyz="0.055 0 -0.017" rpy="0 0.0872665 0"
"""

import rospy
import numpy as np
import tf2_ros
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3
from fiducial_msgs.msg import FiducialTransformArray
from std_msgs.msg import String, Float64, Header
from tf.transformations import quaternion_from_euler, euler_from_quaternion, quaternion_matrix, quaternion_from_matrix, quaternion_multiply
import argparse
import os
import sys
import yaml
from functools import partial

# Add behavior creator path for importing fryer slot functionality
sys.path.append('/home/flippy/releases/develop/src/grillbot/miso_behaviors/src')
try:
    from miso_behaviors.behavior_creator import BehaviorCreator
except ImportError as e:
    rospy.logwarn(f"Could not import BehaviorCreator: {e}")
    BehaviorCreator = None


class DiamondPoseEstimator:
    """Estimates diamond pose based on front and back marker observations"""
    
    def __init__(self, diamond_frame_id='diamond', camera_frame_id='camera_frame', base_frame_id='base_link', pose_history_duration=5.0, use_median=False, back_markers_only=False, back_marker_weight=3.0):
        self.diamond_frame_id = diamond_frame_id
        self.camera_frame_id = camera_frame_id
        self.base_frame_id = base_frame_id
        self.pose_history_duration = pose_history_duration  # seconds
        self.use_median = use_median  # Use median instead of mean for averaging
        self.back_markers_only = back_markers_only  # Use only back markers
        self.back_marker_weight = back_marker_weight  # Weight multiplier for back markers (default 3x)
        
        # TF2 setup for coordinate transformations
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        
        # Initialize behavior creator for slot pose retrieval
        self._init_behavior_creator()
        
        # Get fryer configuration from ROS parameters
        self._init_fryer_configuration()

        # Get all slot poses for fryers and hanger tools
        self.fryer_slots, self.hanger_tool_slots = self.get_all_slot_poses()
        # for slots in self.fryer_slots:
        #     rospy.loginfo(f"Fryer slot pose: {slots} -> {self.fryer_slots[slots]}")

        # Transform from diamond to front marker (50's)
        # xyz="0.096 0 -0.015" rpy="0 -0.174533 0"
        self.diamond_to_front = self._create_transform_matrix(
            translation=[0.096, 0.0, -0.015],
            rpy=[0.0, -0.174533, 0.0]
        )
        
        # Transform from diamond to back marker (80's) 
        # xyz="0.055 0 -0.017" rpy="0 0.0872665 0"
        self.diamond_to_back = self._create_transform_matrix(
            translation=[0.055, 0.0, -0.017],
            rpy=[0.0, 0.0872665, 0.0]
        )
        
        # Inverse transforms (marker to diamond)
        self.front_to_diamond = np.linalg.inv(self.diamond_to_front)
        self.back_to_diamond = np.linalg.inv(self.diamond_to_back)
        
        # Store marker poses with timestamps
        # Structure: marker_id -> list of {'pose': PoseStamped, 'timestamp': rospy.Time}
        self.front_marker_poses = {}  # marker_id -> list of pose entries
        self.back_marker_poses = {}   # marker_id -> list of pose entries
        
        # Publishers
        self.diamond_pose_pub = rospy.Publisher('/diamond_pose', PoseStamped, queue_size=10)
        self.diamond_transform_pub = rospy.Publisher('/diamond_transform', TransformStamped, queue_size=10)
        
        # Publishers for base_link relative poses
        self.diamond_pose_base_pub = rospy.Publisher('/diamond_pose_base', PoseStamped, queue_size=10)
        self.diamond_transform_base_pub = rospy.Publisher('/diamond_transform_base', TransformStamped, queue_size=10)
        self.closest_slot_distance_pub = rospy.Publisher('/diamond_closest_slot_distance', Float64, queue_size=10)
        self.closest_slot_diff_pub = rospy.Publisher('/diamond_closest_slot_diff', Vector3, queue_size=10)
        

        
        # TF broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        
        # Subscriber
        self.fiducial_sub = rospy.Subscriber('/fiducial_transforms', FiducialTransformArray, 
                                          self.fiducial_callback, queue_size=10)
        
        rospy.loginfo("Diamond Pose Estimator initialized")
        rospy.loginfo(f"Front marker IDs: 50-59, Back marker IDs: 80-89")
        rospy.loginfo(f"Publishing diamond pose (camera frame) to: {self.diamond_pose_pub.resolved_name}")
        rospy.loginfo(f"Publishing diamond pose (base frame) to: {self.diamond_pose_base_pub.resolved_name}")
        rospy.loginfo(f"Configured for {self.num_fryers} fryers with {self.num_fryer_slots} total slots")
        rospy.loginfo(f"Camera frame: {self.camera_frame_id}, Base frame: {self.base_frame_id}")
        
    def _create_transform_matrix(self, translation, rpy):
        """Create 4x4 transformation matrix from translation and RPY angles"""
        # Convert RPY to quaternion
        quat = quaternion_from_euler(rpy[0], rpy[1], rpy[2])
        
        # Create transformation matrix
        T = quaternion_matrix(quat)
        T[0:3, 3] = translation
        
        return T
    
    def _init_behavior_creator(self):
        """Initialize behavior creator for slot pose retrieval"""
        if BehaviorCreator is None:
            rospy.logwarn("BehaviorCreator not available, slot pose functionality disabled")
            self.behavior_creator = None
            return
            
        try:
            self._env = BehaviorCreator.load_environment()
            
            self.behavior_creator = BehaviorCreator(
                env=self._env,
                preview=False,
                no_basket=True,  # Use TF frames instead of basket poses
                plan_only=True,
                use_offsets=True,  # Enable offsets for accurate poses
                ignore_vision=True
            )
            rospy.loginfo("BehaviorCreator initialized for slot pose retrieval")
        except Exception as e:
            rospy.logerr(f"Failed to initialize BehaviorCreator: {e}")
            self.behavior_creator = None
    
    def _init_fryer_configuration(self):
        """Initialize fryer configuration from ROS parameters"""
        try:
            # Get number of fryer slots from ROS parameter
            self.num_fryer_slots = rospy.get_param('/install/environment/num_fryer_slots', 4)
            self.num_fryers = self.num_fryer_slots // 2
            
            rospy.loginfo(f"Configured for {self.num_fryers} fryers with {self.num_fryer_slots} total slots")
            
            # Validate configuration
            if self.num_fryer_slots % 2 != 0:
                rospy.logwarn(f"Number of fryer slots ({self.num_fryer_slots}) is odd, may cause issues")
            
            if self.num_fryers < 1:
                rospy.logwarn(f"Invalid number of fryers ({self.num_fryers}), defaulting to 2")
                self.num_fryers = 2
                self.num_fryer_slots = 4
                
        except Exception as e:
            rospy.logerr(f"Failed to get fryer configuration from parameters: {e}")
            # Default fallback values
            self.num_fryer_slots = 4
            self.num_fryers = 2
            rospy.logwarn(f"Using default configuration: {self.num_fryers} fryers, {self.num_fryer_slots} slots")

    def get_all_slot_poses(self):
        """Get poses for all fryer slots using behavior creator
        
        Returns:
            dict: Dictionary of slot poses with keys as (fryer_id, slot) and values as geometry_msgs.Pose
        """
        if self.behavior_creator is None:
            return {}
        
        fryer_slot_poses = {}
        hanger_tool_slot_poses = {}
        for fryer_id in range(1, self.num_fryers + 1):
            for slot in ['left', 'right']:
                fryer_slot_pose = self.get_fryer_slot_pose(fryer_id, slot)
                hanger_tool_slot_pose = self.get_fryer_hanger_tool_slot_pose(fryer_id, slot)
                if fryer_slot_pose is not None:
                    fryer_slot_poses[(fryer_id, slot)] = fryer_slot_pose
                else:
                    rospy.logwarn(f"Failed to get pose for fryer_{fryer_id}_{slot}")
                if hanger_tool_slot_pose is not None:
                    hanger_tool_slot_poses[(fryer_id, slot)] = hanger_tool_slot_pose
                else:
                    rospy.logwarn(f"Failed to get hanger tool slot pose for fryer_{fryer_id}_{slot}")
        
        return fryer_slot_poses, hanger_tool_slot_poses
    
    def get_fryer_slot_pose(self, fryer_id, slot, basket=None, apply_offset=True):
        """Get fryer slot pose using behavior creator
        
        Args:
            fryer_id (int): Fryer ID (1, 2, etc.)
            slot (str): Slot side ('left' or 'right')
            basket (int, optional): Basket ID for offset calculation
            apply_offset (bool): Whether to apply offsets
            
        Returns:
            geometry_msgs.Pose: Fryer slot pose in base_link frame, or None if failed
        """
        if self.behavior_creator is None:
            return None
            
        try:
            pose = self.behavior_creator.get_fryer_slot(
                fryer_id=fryer_id,
                slot=slot,
                basket=basket,
                apply_offset=apply_offset
            )
            return pose
        except Exception as e:
            rospy.logwarn(f"Failed to get fryer slot pose for fryer_{fryer_id}_{slot}: {e}")
            return None
    
    def get_fryer_hanger_tool_slot_pose(self, fryer_id, slot, basket=None, apply_offset=True):
        """Get fryer hanger tool slot pose using behavior creator
        
        Args:
            fryer_id (int): Fryer ID (1, 2, etc.)
            slot (str): Slot side ('left' or 'right') 
            basket (int, optional): Basket ID for offset calculation
            apply_offset (bool): Whether to apply offsets
            
        Returns:
            geometry_msgs.Pose: Hanger tool slot pose in base_link frame, or None if failed
        """
        if self.behavior_creator is None:
            return None
            
        try:
            pose = self.behavior_creator.get_fryer_hanger_tool_slot(
                fryer_id=fryer_id,
                slot=slot,
                basket=basket,
                apply_offset=apply_offset
            )
            return pose
        except Exception as e:
            rospy.logwarn(f"Failed to get hanger tool slot pose for fryer_{fryer_id}_{slot}: {e}")
            return None
    
    def _pose_to_matrix(self, pose):
        """Convert geometry_msgs/Pose to 4x4 transformation matrix"""
        # Extract quaternion
        quat = [pose.orientation.x, pose.orientation.y, 
                pose.orientation.z, pose.orientation.w]
        
        # Create transformation matrix
        T = quaternion_matrix(quat)
        T[0, 3] = pose.position.x
        T[1, 3] = pose.position.y  
        T[2, 3] = pose.position.z
        
        return T
    
    def _matrix_to_pose(self, matrix):
        """Convert 4x4 transformation matrix to geometry_msgs/Pose"""
        pose = PoseStamped()
        
        # Extract translation
        pose.pose.position.x = matrix[0, 3]
        pose.pose.position.y = matrix[1, 3]
        pose.pose.position.z = matrix[2, 3]
        
        # Extract rotation
        quat = quaternion_from_matrix(matrix)
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]
        
        return pose
        
    def _transform_pose_to_base_frame(self, pose_stamped):
        """Transform pose from camera frame to base_link frame using TF2"""
        try:
            # Wait for transform to be available (with timeout)
            transform_timeout = rospy.Duration(1.0)
            
            # Get the transform from camera frame to base frame
            transform = self.tf_buffer.lookup_transform(
                self.base_frame_id,  # target frame
                self.camera_frame_id,  # source frame
                pose_stamped.header.stamp,  # time
                transform_timeout
            )
            
            # Transform the pose
            transformed_pose = tf2_geometry_msgs.do_transform_pose(pose_stamped, transform)
            transformed_pose.header.frame_id = self.base_frame_id
            
            return transformed_pose
            
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, 
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn(f"Failed to transform pose to {self.base_frame_id}: {e}")
            return None
        
    def fiducial_callback(self, msg):
        """Process incoming fiducial transform messages"""
        current_time = msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now()
        
        # Process each detected marker
        for transform in msg.transforms:
            marker_id = transform.fiducial_id
            
            # Create pose from transform
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            
            # Create pose entry with timestamp
            pose_entry = {
                'pose': pose,
                'timestamp': current_time
            }
            
            # Categorize markers and add to history
            if 50 <= marker_id <= 59:  # Front markers
                if marker_id not in self.front_marker_poses:
                    self.front_marker_poses[marker_id] = []
                self.front_marker_poses[marker_id].append(pose_entry)
                rospy.logdebug(f"Updated front marker {marker_id} pose")
            elif 80 <= marker_id <= 89:  # Back markers
                if marker_id not in self.back_marker_poses:
                    self.back_marker_poses[marker_id] = []
                self.back_marker_poses[marker_id].append(pose_entry)
                rospy.logdebug(f"Updated back marker {marker_id} pose")
            else:
                rospy.logdebug(f"Ignoring marker {marker_id} (not in 50s or 80s range)")
        
        # Clean up old poses
        self._cleanup_old_pose_history(current_time)
        
        # Calculate and publish diamond pose
        self.calculate_and_publish_diamond_pose(msg.header)
    
    def calculate_and_publish_diamond_pose(self, header):
        """Calculate diamond pose from available marker observations within the time window"""
        current_time = header.stamp if header.stamp != rospy.Time(0) else rospy.Time.now()
        diamond_poses = []  # List of (transform_matrix, weight, marker_type)
        
        # Calculate diamond pose from recent front marker observations (if not back_markers_only)
        if not self.back_markers_only:
            for marker_id, pose_history in self.front_marker_poses.items():
                # Filter poses to only include recent ones
                recent_poses = [entry for entry in pose_history 
                              if (current_time - entry['timestamp']).to_sec() <= self.pose_history_duration]
                
                for pose_entry in recent_poses:
                    try:
                        # Get camera to marker transform
                        camera_to_marker = self._pose_to_matrix(pose_entry['pose'].pose)
                        
                        # Calculate camera to diamond transform
                        camera_to_diamond = camera_to_marker @ self.front_to_diamond
                        
                        # Log individual marker contribution
                        marker_pos = camera_to_marker[0:3, 3]
                        diamond_pos = camera_to_diamond[0:3, 3]
                        rospy.loginfo(f"Front marker {marker_id}: marker_pos=[{marker_pos[0]:.3f}, {marker_pos[1]:.3f}, {marker_pos[2]:.3f}] "
                                     f"-> diamond_pos=[{diamond_pos[0]:.3f}, {diamond_pos[1]:.3f}, {diamond_pos[2]:.3f}]")
                        
                        diamond_poses.append((camera_to_diamond, 1.0, 'front'))
                        rospy.logdebug(f"Used front marker {marker_id} pose from {(current_time - pose_entry['timestamp']).to_sec():.2f}s ago")
                        
                    except Exception as e:
                        rospy.logwarn(f"Error calculating diamond pose from front marker {marker_id}: {e}")
        
        # Calculate diamond pose from recent back marker observations
        for marker_id, pose_history in self.back_marker_poses.items():
            # Filter poses to only include recent ones
            recent_poses = [entry for entry in pose_history 
                          if (current_time - entry['timestamp']).to_sec() <= self.pose_history_duration]
            
            for pose_entry in recent_poses:
                try:
                    # Get camera to marker transform  
                    camera_to_marker = self._pose_to_matrix(pose_entry['pose'].pose)
                    
                    # Calculate camera to diamond transform
                    camera_to_diamond = camera_to_marker @ self.back_to_diamond
                    
                    # Log individual marker contribution
                    marker_pos = camera_to_marker[0:3, 3]
                    diamond_pos = camera_to_diamond[0:3, 3]
                    rospy.loginfo(f"Back marker {marker_id}: marker_pos=[{marker_pos[0]:.3f}, {marker_pos[1]:.3f}, {marker_pos[2]:.3f}] "
                                 f"-> diamond_pos=[{diamond_pos[0]:.3f}, {diamond_pos[1]:.3f}, {diamond_pos[2]:.3f}]")
                    
                    diamond_poses.append((camera_to_diamond, self.back_marker_weight, 'back'))
                    rospy.logdebug(f"Used back marker {marker_id} pose from {(current_time - pose_entry['timestamp']).to_sec():.2f}s ago")
                    
                except Exception as e:
                    rospy.logwarn(f"Error calculating diamond pose from back marker {marker_id}: {e}")
        
        if not diamond_poses:
            rospy.logdebug("No valid recent marker observations to calculate diamond pose")
            return
        
        # Average all available diamond pose estimates
        avg_diamond_pose = self._average_poses(diamond_poses)
        
        # Log the averaging result
        avg_pos = avg_diamond_pose[0:3, 3]
        all_positions = np.array([item[0][0:3, 3] for item in diamond_poses])  # Extract matrix from tuple
        std_dev = np.std(all_positions, axis=0)
        rospy.loginfo(f"Averaged {len(diamond_poses)} estimates -> diamond_pos=[{avg_pos[0]:.3f}, {avg_pos[1]:.3f}, {avg_pos[2]:.3f}] "
                     f"std=[{std_dev[0]:.3f}, {std_dev[1]:.3f}, {std_dev[2]:.3f}]")
        
        # Convert to PoseStamped
        diamond_pose_stamped = self._matrix_to_pose(avg_diamond_pose)
        diamond_pose_stamped.header = header
        diamond_pose_stamped.header.frame_id = self.camera_frame_id
        
        # WORKAROUND: Correct for camera_frame coordinate system issues
        # The camera_frame has rpy="${pi} 0 0" which affects the pose
        # Invert Z position to correct the depth reading
        diamond_pose_stamped.pose.position.z = -diamond_pose_stamped.pose.position.z
        
        # Also need to adjust orientation to account for the 180° X rotation in camera_frame
        # This rotation flips the coordinate frame, so we need to apply a corrective rotation
        # Create a 180° rotation around X-axis quaternion
        q_flip_x = quaternion_from_euler(np.pi, 0, 0)
        # Apply the correction to the orientation
        orig_quat = [diamond_pose_stamped.pose.orientation.x,
                     diamond_pose_stamped.pose.orientation.y,
                     diamond_pose_stamped.pose.orientation.z,
                     diamond_pose_stamped.pose.orientation.w]
        corrected_quat = quaternion_multiply(q_flip_x, orig_quat)
        diamond_pose_stamped.pose.orientation.x = corrected_quat[0]
        diamond_pose_stamped.pose.orientation.y = corrected_quat[1]
        diamond_pose_stamped.pose.orientation.z = corrected_quat[2]
        diamond_pose_stamped.pose.orientation.w = corrected_quat[3]
        
        # Publish PoseStamped (camera frame)
        self.diamond_pose_pub.publish(diamond_pose_stamped)
        
        # Transform and publish pose relative to base_link
        diamond_pose_base = self._transform_pose_to_base_frame(diamond_pose_stamped)
        if diamond_pose_base is not None:
            self.diamond_pose_base_pub.publish(diamond_pose_base)
            
            # Compare diamond position to closest slot
            closest_slot = self.find_closest_slot_to_diamond(diamond_pose_base)
            if closest_slot is not None:
                self._publish_closest_slot_info(closest_slot, diamond_pose_base.header)
            
            # Publish TransformStamped for base_link
            transform_stamped_base = TransformStamped()
            transform_stamped_base.header = diamond_pose_base.header
            transform_stamped_base.child_frame_id = self.diamond_frame_id
            transform_stamped_base.transform.translation.x = diamond_pose_base.pose.position.x
            transform_stamped_base.transform.translation.y = diamond_pose_base.pose.position.y
            transform_stamped_base.transform.translation.z = diamond_pose_base.pose.position.z
            transform_stamped_base.transform.rotation = diamond_pose_base.pose.orientation
            
            self.diamond_transform_base_pub.publish(transform_stamped_base)
        
        # Publish TransformStamped (camera frame - for backward compatibility)
        transform_stamped = TransformStamped()
        transform_stamped.header = header
        transform_stamped.header.frame_id = self.camera_frame_id
        transform_stamped.child_frame_id = self.diamond_frame_id
        transform_stamped.transform.translation.x = diamond_pose_stamped.pose.position.x
        transform_stamped.transform.translation.y = diamond_pose_stamped.pose.position.y
        transform_stamped.transform.translation.z = diamond_pose_stamped.pose.position.z
        transform_stamped.transform.rotation = diamond_pose_stamped.pose.orientation
        
        self.diamond_transform_pub.publish(transform_stamped)
        
        # Broadcast TF
        self.tf_broadcaster.sendTransform(transform_stamped)
        
        rospy.loginfo(f"Published diamond pose from {len(diamond_poses)} recent marker observation(s)")
        rospy.logdebug(f"Diamond position: x={diamond_pose_stamped.pose.position.x:.3f}, "
                      f"y={diamond_pose_stamped.pose.position.y:.3f}, "
                      f"z={diamond_pose_stamped.pose.position.z:.3f}")
    
    def _cleanup_old_pose_history(self, current_time):
        """Remove pose entries older than the history duration"""
        cutoff_time = current_time - rospy.Duration(self.pose_history_duration)
        
        # Clean up front marker poses
        for marker_id in list(self.front_marker_poses.keys()):
            # Filter out old poses
            self.front_marker_poses[marker_id] = [
                entry for entry in self.front_marker_poses[marker_id]
                if entry['timestamp'] > cutoff_time
            ]
            # Remove empty lists
            if not self.front_marker_poses[marker_id]:
                del self.front_marker_poses[marker_id]
        
        # Clean up back marker poses
        for marker_id in list(self.back_marker_poses.keys()):
            # Filter out old poses
            self.back_marker_poses[marker_id] = [
                entry for entry in self.back_marker_poses[marker_id]
                if entry['timestamp'] > cutoff_time
            ]
            # Remove empty lists
            if not self.back_marker_poses[marker_id]:
                del self.back_marker_poses[marker_id]
    
    def _average_poses(self, pose_data):
        """Average multiple 4x4 pose matrices with weighted averaging and outlier rejection
        
        Args:
            pose_data: List of (transform_matrix, weight, marker_type) tuples
        """
        if len(pose_data) == 1:
            return pose_data[0][0]  # Return just the transform matrix
        
        # Extract matrices, weights, and types
        pose_matrices = [item[0] for item in pose_data]
        weights = np.array([item[1] for item in pose_data])
        marker_types = [item[2] for item in pose_data]
        
        # Extract all translations
        translations = np.array([T[0:3, 3] for T in pose_matrices])
        
        # Use median for outlier rejection
        if len(translations) >= 3:
            median_trans = np.median(translations, axis=0)
            distances = np.linalg.norm(translations - median_trans, axis=1)
            median_distance = np.median(distances)
            
            # Keep only poses within 2x the median distance (adaptive threshold)
            # Use at least 5cm threshold to avoid being too aggressive
            threshold = max(median_distance * 2.0, 0.05)
            valid_indices = distances < threshold
            
            num_rejected = len(translations) - np.sum(valid_indices)
            if num_rejected > 0:
                rospy.loginfo(f"Outlier rejection: rejected {num_rejected}/{len(translations)} poses (threshold={threshold:.3f}m)")
            
            if np.sum(valid_indices) > 0:
                pose_matrices = [pose_matrices[i] for i in range(len(pose_matrices)) if valid_indices[i]]
                weights = weights[valid_indices]
                marker_types = [marker_types[i] for i in range(len(marker_types)) if valid_indices[i]]
            else:
                rospy.logwarn("All poses rejected as outliers, using all poses")
        
        # Count front vs back markers after outlier rejection
        num_front = sum(1 for t in marker_types if t == 'front')
        num_back = sum(1 for t in marker_types if t == 'back')
        total_weight = np.sum(weights)
        rospy.loginfo(f"Averaging: {num_front} front (weight=1.0 each) + {num_back} back (weight={self.back_marker_weight} each), total_weight={total_weight:.1f}")
        
        # Average translations (use median if enabled for better outlier resistance)
        if self.use_median:
            # For median, ignore weights (median is not weight-compatible)
            avg_translation = np.median([T[0:3, 3] for T in pose_matrices], axis=0)
        else:
            # Weighted average
            weighted_translations = np.array([T[0:3, 3] * weights[i] for i, T in enumerate(pose_matrices)])
            avg_translation = np.sum(weighted_translations, axis=0) / total_weight
        
        # Average rotations using weighted quaternion averaging
        quaternions = []
        for T in pose_matrices:
            quat = quaternion_from_matrix(T)
            quaternions.append(quat)
        
        # Weighted quaternion averaging
        if self.use_median:
            # For median, use simple mean
            avg_quat = np.mean(quaternions, axis=0)
        else:
            # Apply weights to each quaternion
            weighted_quats = np.array([quaternions[i] * weights[i] for i in range(len(quaternions))])
            avg_quat = np.sum(weighted_quats, axis=0) / total_weight
        avg_quat = avg_quat / np.linalg.norm(avg_quat)  # Normalize
        
        # Create averaged transformation matrix
        avg_matrix = quaternion_matrix(avg_quat)
        avg_matrix[0:3, 3] = avg_translation
        
        return avg_matrix
    
    def find_closest_slot_to_diamond(self, diamond_pose_base):
        """Compare diamond position to closest fryer or hanger slot
        
        Args:
            diamond_pose_base (geometry_msgs.PoseStamped): Diamond pose in base_link frame
            
        Returns:
            dict: Information about closest slot with keys:
                - 'type': 'fryer' or 'hanger'  
                - 'fryer_id': fryer ID
                - 'slot': slot side ('left' or 'right')
                - 'distance': Euclidean distance to slot
                - 'pose': geometry_msgs.Pose of the closest slot
                - 'position_diff': [dx, dy, dz] difference vector
        """
        if diamond_pose_base is None:
            rospy.logwarn("Diamond pose is None")
            return None
            
        diamond_pos = diamond_pose_base.pose.position
        diamond_position = np.array([diamond_pos.x, diamond_pos.y, diamond_pos.z])
        
        closest_slot = None
        min_distance = float('inf')
        
        # Check all stored fryer slots
        for (fryer_id, slot), fryer_slot_pose in self.fryer_slots.items():
            slot_pos = np.array([
                fryer_slot_pose.position.x,
                fryer_slot_pose.position.y, 
                fryer_slot_pose.position.z
            ])
            distance = np.linalg.norm(diamond_position - slot_pos)
            
            if distance < min_distance:
                min_distance = distance
                closest_slot = {
                    'type': 'fryer',
                    'fryer_id': fryer_id,
                    'slot': slot,
                    'distance': distance,
                    'pose': fryer_slot_pose,
                    'position_diff': diamond_position - slot_pos
                }
        
        # Check all stored hanger tool slots
        for (fryer_id, slot), hanger_slot_pose in self.hanger_tool_slots.items():
            slot_pos = np.array([
                hanger_slot_pose.position.x,
                hanger_slot_pose.position.y,
                hanger_slot_pose.position.z
            ])
            distance = np.linalg.norm(diamond_position - slot_pos)
            
            if distance < min_distance:
                min_distance = distance
                closest_slot = {
                    'type': 'hanger',
                    'fryer_id': fryer_id,
                    'slot': slot,
                    'distance': distance,
                    'pose': hanger_slot_pose,
                    'position_diff': diamond_position - slot_pos
                }
        
        # Doesn't seem correct
        if closest_slot is not None:
            rospy.loginfo(f"Closest slot to diamond: {closest_slot['type']} slot "
                         f"{closest_slot['fryer_id']}_{closest_slot['slot']}, "
                         f"distance: {closest_slot['distance']:.3f}m, "
                         f"diff: [{closest_slot['position_diff'][0]:.3f}, "
                         f"{closest_slot['position_diff'][1]:.3f}, "
                         f"{closest_slot['position_diff'][2]:.3f}]")
        
        return closest_slot
    
    def _publish_closest_slot_info(self, closest_slot, header):
        """Publish closest slot information to ROS topics
        
        Args:
            closest_slot (dict): Closest slot information
            header (std_msgs.Header): Header for timestamp and frame info
        """
        try:
            # Publish distance as Float64
            distance_msg = Float64()
            distance_msg.data = closest_slot['distance']
            self.closest_slot_distance_pub.publish(distance_msg)
            
            # Publish position difference as Vector3
            diff_msg = Vector3()
            diff_msg.x = closest_slot['position_diff'][0]
            diff_msg.y = closest_slot['position_diff'][1] 
            diff_msg.z = closest_slot['position_diff'][2]
            self.closest_slot_diff_pub.publish(diff_msg)
            
            rospy.logdebug(f"Published closest slot distance: {closest_slot['distance']:.3f}m")
            
        except Exception as e:
            rospy.logwarn(f"Failed to publish closest slot info: {e}")
    
    def cleanup_old_poses(self, max_age_sec=1.0):
        """Legacy method for backward compatibility - now uses pose history cleanup"""
        current_time = rospy.Time.now()
        self._cleanup_old_pose_history(current_time)


def main():
    # Parse arguments
    parser = argparse.ArgumentParser(description='Diamond Pose Estimator Node')
    parser.add_argument('--diamond_frame_id', default='diamond', 
                       help='Frame ID for the diamond')
    parser.add_argument('--camera_frame_id', default='camera_frame',
                       help='Frame ID for the camera')
    parser.add_argument('--base_frame_id', default='base_link',
                       help='Frame ID for the robot base')
    parser.add_argument('--cleanup_rate', type=float, default=5.0,
                       help='Rate for cleaning up old poses (Hz)')
    parser.add_argument('--pose_history_duration', type=float, default=5.0,
                       help='Duration in seconds for pose history averaging')
    parser.add_argument('--use_median', action='store_true',
                       help='Use median instead of mean for averaging (more robust to outliers)')
    parser.add_argument('--back_markers_only', action='store_true',
                       help='Use only back markers (80s) for diamond pose estimation')
    parser.add_argument('--back_marker_weight', type=float, default=3.0,
                       help='Weight multiplier for back markers vs front markers (default 3.0)')
    
    args = parser.parse_args()
    
    # Initialize ROS node
    rospy.init_node('diamond_pose_estimator', anonymous=True)
    
    # Create estimator
    estimator = DiamondPoseEstimator(
        diamond_frame_id=args.diamond_frame_id,
        camera_frame_id=args.camera_frame_id,
        base_frame_id=args.base_frame_id,
        pose_history_duration=args.pose_history_duration,
        use_median=args.use_median,
        back_markers_only=args.back_markers_only,
        back_marker_weight=args.back_marker_weight
    )
    
    rospy.loginfo(f"Back marker weight: {args.back_marker_weight}x (front markers=1.0x)")
    
    # Set up periodic cleanup
    cleanup_rate = rospy.Rate(args.cleanup_rate)
    
    rospy.loginfo("Diamond Pose Estimator node started")
    rospy.loginfo("Waiting for fiducial transforms...")
    
    try:
        while not rospy.is_shutdown():
            # Periodic cleanup of old poses
            estimator.cleanup_old_poses()
            cleanup_rate.sleep()
            
    except KeyboardInterrupt:
        rospy.loginfo("Shutting down Diamond Pose Estimator")


if __name__ == '__main__':
    main()