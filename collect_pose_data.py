#!/usr/bin/env python3

import rospy
import sys
import threading
import json
import os
from datetime import datetime
from geometry_msgs.msg import PoseStamped
import tf.transformations as tf_trans
import math

class PoseDataCollector:
    def __init__(self):
        rospy.init_node('pose_data_collector', anonymous=True)
        
        # Data storage
        self.collected_data = []
        self.latest_pose = None
        self.pose_lock = threading.Lock()
        
        # Subscribe to the pbvs aruco pose topic
        self.pose_sub = rospy.Subscriber('/pbvs/aruco_pose', PoseStamped, self.pose_callback)
        
        # Wait for first pose message
        rospy.loginfo("Waiting for pose messages on /pbvs/aruco_pose...")
        self.wait_for_pose()
        
        rospy.loginfo("✓ Connected to /pbvs/aruco_pose topic")
        rospy.loginfo("Ready to collect pose data!")
        
    def wait_for_pose(self):
        """Wait for the first pose message to arrive"""
        timeout = 30.0  # 30 second timeout
        start_time = rospy.Time.now()
        
        while self.latest_pose is None and not rospy.is_shutdown():
            if (rospy.Time.now() - start_time).to_sec() > timeout:
                rospy.logerr("Timeout waiting for pose messages. Is the pbvs_with_basket_spawner node running?")
                rospy.logerr("Expected topic: /pbvs/aruco_pose")
                sys.exit(1)
            rospy.sleep(0.1)
    
    def pose_callback(self, pose_msg):
        """Callback for pose messages"""
        with self.pose_lock:
            self.latest_pose = pose_msg
    
    def get_current_pose_data(self):
        """Get the current pose data with calculations"""
        with self.pose_lock:
            if self.latest_pose is None:
                return None
            
            pose = self.latest_pose
            
            # Extract position and orientation
            pos = pose.pose.position
            quat = pose.pose.orientation
            
            # Calculate distance from camera
            distance = math.sqrt(pos.x**2 + pos.y**2 + pos.z**2)
            
            # Convert quaternion to Euler angles
            euler = tf_trans.euler_from_quaternion([quat.x, quat.y, quat.z, quat.w])
            roll_deg = math.degrees(euler[0])
            pitch_deg = math.degrees(euler[1])
            yaw_deg = math.degrees(euler[2])
            
            # Create data structure
            pose_data = {
                'timestamp': pose.header.stamp.to_sec(),
                'frame_id': pose.header.frame_id,
                'position': {
                    'x': pos.x,
                    'y': pos.y,
                    'z': pos.z,
                    'distance': distance
                },
                'orientation': {
                    'quaternion': {
                        'x': quat.x,
                        'y': quat.y,
                        'z': quat.z,
                        'w': quat.w
                    },
                    'euler_degrees': {
                        'roll': roll_deg,
                        'pitch': pitch_deg,
                        'yaw': yaw_deg
                    }
                }
            }
            
            return pose_data
    
    def analyze_camera_orientation(self, position, euler_degrees):
        """Analyze camera frame orientation based on pose data"""
        x, y, z = position['x'], position['y'], position['z']
        roll, pitch, yaw = euler_degrees['roll'], euler_degrees['pitch'], euler_degrees['yaw']
        
        print(f"\n🔍 Camera Frame Analysis:")
        
        # Analyze Z-axis (depth)
        if z > 0:
            print(f"   ✅ Z-axis: Marker in front of camera (Z={z:.3f}m)")
        else:
            print(f"   ❌ Z-axis: Marker behind camera (Z={z:.3f}m) - Check coordinate system!")
        
        # Analyze X and Y positioning
        if abs(x) < 0.01:  # Very small X
            print(f"   📐 X-axis: Marker centered horizontally (X={x:.3f}m)")
        elif x > 0:
            print(f"   📐 X-axis: Marker to the right (X={x:.3f}m)")
        else:
            print(f"   📐 X-axis: Marker to the left (X={x:.3f}m)")
            
        if abs(y) < 0.01:  # Very small Y
            print(f"   📐 Y-axis: Marker centered vertically (Y={y:.3f}m)")
        elif y > 0:
            print(f"   📐 Y-axis: Marker above center (Y={y:.3f}m)")
        else:
            print(f"   📐 Y-axis: Marker below center (Y={y:.3f}m)")
        
        # Analyze orientation for frontal markers
        if abs(roll) < 15 and abs(pitch) < 15 and abs(yaw) < 15:
            print(f"   ✅ Orientation: Marker appears frontal (small rotations)")
        else:
            print(f"   📊 Orientation: Marker rotated - R:{roll:.1f}° P:{pitch:.1f}° Y:{yaw:.1f}°")
            
        print(f"   💡 Expected for typical camera setup:")
        print(f"      • Marker straight ahead → X≈0, Y≈0, Z>0")
        print(f"      • Marker to camera's right → X>0")
        print(f"      • Marker above camera → Y>0 (or Y<0 depending on convention)")
    
    def display_current_pose(self):
        """Display the current pose in a readable format"""
        pose_data = self.get_current_pose_data()
        if pose_data is None:
            print("No pose data available")
            return
        
        pos = pose_data['position']
        euler = pose_data['orientation']['euler_degrees']
        
        print(f"\n📍 Current Pose Data:")
        print(f"   Frame: {pose_data['frame_id']}")
        print(f"   Position (m): X={pos['x']:.4f}, Y={pos['y']:.4f}, Z={pos['z']:.4f}")
        print(f"   Distance: {pos['distance']:.4f}m ({pos['distance']*1000:.1f}mm)")
        print(f"   Rotation (°): Roll={euler['roll']:.2f}, Pitch={euler['pitch']:.2f}, Yaw={euler['yaw']:.2f}")
        
        # Analyze camera frame orientation
        self.analyze_camera_orientation(pos, euler)
    
    def collect_measurement(self):
        """Collect a single measurement with user input"""
        print("\n" + "="*60)
        print("📏 POSE MEASUREMENT COLLECTION")
        print("="*60)
        print("Instructions:")
        print("1. Position the ArUco marker at your desired location")
        print("2. Measure the actual distance from camera to marker")
        print("3. Press ENTER when ready to capture pose")
        print("4. Enter the measured distance")
        
        # Show current pose while user positions marker
        self.display_current_pose()
        
        # Wait for user to press enter
        input("\n🎯 Press ENTER when marker is positioned and you're ready to capture...")
        
        # Capture the pose
        pose_data = self.get_current_pose_data()
        if pose_data is None:
            print("❌ Failed to capture pose data!")
            return False
        
        # Get user input for actual distance
        while True:
            try:
                measured_distance_input = input("\n📐 Enter the measured distance from camera to marker (in mm): ").strip()
                if measured_distance_input.lower() in ['q', 'quit', 'exit']:
                    return False
                
                measured_distance_mm = float(measured_distance_input)
                if measured_distance_mm <= 0:
                    print("❌ Distance must be positive!")
                    continue
                break
            except ValueError:
                print("❌ Please enter a valid number (or 'q' to skip)")
        
        # Add measurement data
        measurement = {
            'measurement_id': len(self.collected_data) + 1,
            'capture_time': datetime.now().isoformat(),
            'measured_distance_mm': measured_distance_mm,
            'measured_distance_m': measured_distance_mm / 1000.0,
            'pose_data': pose_data
        }
        
        # Calculate error
        calculated_distance_mm = pose_data['position']['distance'] * 1000
        distance_error_mm = calculated_distance_mm - measured_distance_mm
        distance_error_percent = (distance_error_mm / measured_distance_mm) * 100
        
        measurement['analysis'] = {
            'calculated_distance_mm': calculated_distance_mm,
            'distance_error_mm': distance_error_mm,
            'distance_error_percent': distance_error_percent
        }
        
        self.collected_data.append(measurement)
        
        # Display results
        print(f"\n✅ Measurement {measurement['measurement_id']} captured!")
        print(f"   Measured distance: {measured_distance_mm:.1f}mm")
        print(f"   Calculated distance: {calculated_distance_mm:.1f}mm")
        print(f"   Error: {distance_error_mm:+.1f}mm ({distance_error_percent:+.1f}%)")
        
        return True
    
    def save_data(self):
        """Save collected data to file"""
        if not self.collected_data:
            print("No data to save!")
            return
        
        # Create filename with timestamp
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename = f"pose_validation_data_{timestamp}.json"
        
        # Get script directory
        script_dir = os.path.dirname(os.path.abspath(__file__))
        filepath = os.path.join(script_dir, filename)
        
        # Prepare data for saving
        save_data = {
            'collection_info': {
                'total_measurements': len(self.collected_data),
                'collection_date': datetime.now().isoformat(),
                'topic': '/pbvs/aruco_pose',
                'script_version': '1.0'
            },
            'measurements': self.collected_data
        }
        
        # Calculate summary statistics
        if len(self.collected_data) > 0:
            errors = [m['analysis']['distance_error_mm'] for m in self.collected_data]
            error_percentages = [m['analysis']['distance_error_percent'] for m in self.collected_data]
            
            save_data['summary'] = {
                'mean_error_mm': sum(errors) / len(errors),
                'max_error_mm': max(errors),
                'min_error_mm': min(errors),
                'mean_error_percent': sum(error_percentages) / len(error_percentages),
                'max_error_percent': max(error_percentages),
                'min_error_percent': min(error_percentages)
            }
        
        # Save to file
        try:
            with open(filepath, 'w') as f:
                json.dump(save_data, f, indent=2)
            print(f"\n💾 Data saved to: {filepath}")
            
            # Display summary
            if 'summary' in save_data:
                summary = save_data['summary']
                print(f"\n📊 Summary Statistics:")
                print(f"   Total measurements: {len(self.collected_data)}")
                print(f"   Mean error: {summary['mean_error_mm']:.1f}mm ({summary['mean_error_percent']:.1f}%)")
                print(f"   Error range: {summary['min_error_mm']:.1f}mm to {summary['max_error_mm']:.1f}mm")
                
        except Exception as e:
            print(f"❌ Error saving data: {e}")
    
    def test_camera_orientation(self):
        """Interactive test to verify camera frame orientation"""
        print("\n" + "="*60)
        print("🧭 CAMERA FRAME ORIENTATION TEST")
        print("="*60)
        print("This test helps verify your camera coordinate system.")
        print("Follow the instructions and observe the pose changes.")
        print()
        print("📹 IMPORTANT: All directions are from the CAMERA'S PERSPECTIVE")
        print("   • 'Right' = what the camera sees on its right side")
        print("   • 'Left' = what the camera sees on its left side") 
        print("   • 'Up' = higher in the camera's field of view")
        print("   • 'Down' = lower in the camera's field of view")
        print()
        print("💡 Tip: If you're behind the camera looking at the marker,")
        print("   the directions will be flipped from your perspective!")
        print()
        
        tests = [
            {
                'name': 'Baseline Position',
                'instruction': 'Hold marker straight in front of camera (30-50cm away)',
                'expected': 'X≈0, Y≈0, Z>0, small rotations'
            },
            {
                'name': 'Right Movement',
                'instruction': 'Move marker to the RIGHT as seen by the camera (camera\'s right side)',
                'expected': 'X should increase (become more positive)'
            },
            {
                'name': 'Left Movement', 
                'instruction': 'Move marker to the LEFT as seen by the camera (camera\'s left side)',
                'expected': 'X should decrease (become more negative)'
            },
            {
                'name': 'Up Movement',
                'instruction': 'Move marker UP as seen by the camera (higher in camera view)',
                'expected': 'Y should change (+ or - depends on convention)'
            },
            {
                'name': 'Down Movement',
                'instruction': 'Move marker DOWN as seen by the camera (lower in camera view)', 
                'expected': 'Y should change opposite to up movement'
            },
            {
                'name': 'Closer Position',
                'instruction': 'Move marker CLOSER to camera (20-30cm)',
                'expected': 'Distance should decrease, Z should decrease'
            },
            {
                'name': 'Farther Position',
                'instruction': 'Move marker FARTHER from camera (60-80cm)',
                'expected': 'Distance should increase, Z should increase'
            }
        ]
        
        results = []
        
        for i, test in enumerate(tests, 1):
            print(f"\n📍 Test {i}/{len(tests)}: {test['name']}")
            print(f"   Instruction: {test['instruction']}")
            print(f"   Expected: {test['expected']}")
            
            input("   👉 Position marker and press ENTER when ready...")
            
            pose_data = self.get_current_pose_data()
            if pose_data:
                pos = pose_data['position']
                euler = pose_data['orientation']['euler_degrees']
                
                print(f"   📊 Result: X={pos['x']:.3f}, Y={pos['y']:.3f}, Z={pos['z']:.3f}")
                print(f"            Distance={pos['distance']:.3f}m")
                print(f"            Roll={euler['roll']:.1f}°, Pitch={euler['pitch']:.1f}°, Yaw={euler['yaw']:.1f}°")
                
                results.append({
                    'test': test['name'],
                    'position': pos,
                    'orientation': euler
                })
            else:
                print("   ❌ No pose data available")
                results.append({'test': test['name'], 'position': None, 'orientation': None})
        
        # Analyze results
        print(f"\n" + "="*60)
        print("📊 ORIENTATION TEST ANALYSIS")
        print("="*60)
        
        valid_results = [r for r in results if r['position'] is not None]
        if len(valid_results) < 2:
            print("❌ Insufficient data for analysis")
            return
        
        # Compare movements
        baseline = next((r for r in valid_results if r['test'] == 'Baseline Position'), None)
        right_move = next((r for r in valid_results if r['test'] == 'Right Movement'), None)
        left_move = next((r for r in valid_results if r['test'] == 'Left Movement'), None)
        up_move = next((r for r in valid_results if r['test'] == 'Up Movement'), None)
        down_move = next((r for r in valid_results if r['test'] == 'Down Movement'), None)
        
        if baseline and right_move:
            x_change = right_move['position']['x'] - baseline['position']['x']
            print(f"Right movement (camera's right): ΔX = {x_change:+.3f}")
            if x_change > 0.01:
                print("✅ X-axis: Increases to camera's right (standard)")
            elif x_change < -0.01:
                print("⚠️  X-axis: Decreases to camera's right (may be flipped)")
            else:
                print("❓ X-axis: No significant change")
        
        if baseline and left_move:
            x_change = left_move['position']['x'] - baseline['position']['x']
            print(f"Left movement (camera's left): ΔX = {x_change:+.3f}")
            if x_change < -0.01:
                print("✅ X-axis: Decreases to camera's left (standard)")
            elif x_change > 0.01:
                print("⚠️  X-axis: Increases to camera's left (may be flipped)")
        
        if baseline and up_move:
            y_change = up_move['position']['y'] - baseline['position']['y']
            print(f"Up movement (higher in camera view): ΔY = {y_change:+.3f}")
            if abs(y_change) > 0.01:
                if y_change > 0:
                    print("📊 Y-axis: Increases upward")
                else:
                    print("📊 Y-axis: Decreases upward")
            else:
                print("❓ Y-axis: No significant change")
        
        if baseline and down_move:
            y_change = down_move['position']['y'] - baseline['position']['y']
            print(f"Down movement (lower in camera view): ΔY = {y_change:+.3f}")
        
        # Check Z-axis consistency
        z_values = [r['position']['z'] for r in valid_results if r['position']['z'] > 0]
        if len(z_values) == len(valid_results):
            print("✅ Z-axis: All markers in front of camera")
        else:
            print("❌ Z-axis: Some markers appear behind camera - check coordinate system!")
        
        print(f"\n💡 Camera Frame Summary:")
        print(f"   • X-axis: {'Right=positive' if (right_move and right_move['position']['x'] > baseline['position']['x']) else 'Check X-axis behavior'}")
        print(f"   • Y-axis: Check up/down movement patterns above")
        print(f"   • Z-axis: {'Forward=positive' if all(z > 0 for z in z_values) else 'May be flipped'}")
        
        return results
    
    def run(self):
        """Main collection loop"""
        print("\n🤖 ArUco Pose Data Collector")
        print("=" * 50)
        print("This script will help you validate ArUco pose accuracy")
        print("by comparing calculated distances with measured distances.")
        print("\nCommands:")
        print("  ENTER - Capture current pose")
        print("  'q' - Quit and save data")
        print("  's' - Show current pose")
        print("  'o' - Camera orientation test")
        print("=" * 50)
        
        try:
            while not rospy.is_shutdown():
                print(f"\n📈 Measurements collected: {len(self.collected_data)}")
                command = input("Ready for next measurement (ENTER to capture, 's' to show pose, 'o' for orientation test, 'q' to quit): ").strip().lower()
                
                if command in ['q', 'quit', 'exit']:
                    break
                elif command in ['s', 'show']:
                    self.display_current_pose()
                elif command in ['o', 'orientation', 'test']:
                    self.test_camera_orientation()
                elif command == '':
                    success = self.collect_measurement()
                    if not success:
                        break
                else:
                    print("❓ Unknown command. Use ENTER to capture, 's' to show pose, 'o' for orientation test, or 'q' to quit.")
                    
        except KeyboardInterrupt:
            print("\n\n⚠️  Interrupted by user")
        
        # Save data before exiting
        if self.collected_data:
            self.save_data()
        else:
            print("\n📝 No measurements collected.")
        
        print("\n👋 Goodbye!")

def main():
    try:
        collector = PoseDataCollector()
        collector.run()
    except rospy.ROSInterruptException:
        print("\n⚠️  ROS interrupted")
    except Exception as e:
        print(f"\n❌ Error: {e}")

if __name__ == '__main__':
    main()