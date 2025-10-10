#!/bin/bash

# Camera Calibration to URDF Workflow
# This script demonstrates the complete workflow from calibration to URDF update

echo "=========================================="
echo "   📹 CAMERA CALIBRATION TO URDF WORKFLOW"
echo "=========================================="
echo

echo "🎯 This workflow will:"
echo "1. Run camera calibration in the pbvs_with_basket_spawner launch file"
echo "2. Generate the proper URDF transform format"
echo "3. Show you exactly what to copy into your URDF"
echo

echo "📋 Steps to follow:"
echo

echo "STEP 1: Run calibration mode"
echo "----------------------------------------"
echo "roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch calibration_mode:=true"
echo
echo "  • This will use the same camera selection as normal operation"
echo "  • Place basket with ArUco marker at fryer_3_right_slot"
echo "  • Move basket gently to collect 20+ observations"
echo "  • Calibration will run automatically"
echo

echo "STEP 2: Copy calibration output"
echo "----------------------------------------"
echo "The calibration will output something like:"
echo
echo "📋 URDF Format (copy this to your URDF file):"
echo '<origin xyz="0.123456 0.234567 0.345678" rpy="0.000000 0.000000 0.000000" />'
echo

echo "STEP 3: Update URDF file"
echo "----------------------------------------"
echo "Edit: /home/flippy/releases/3.3.8-noetic/src/chippy_description/urdf/zimmer_geh6040il_03_flat.urdf.xacro"
echo
echo "Replace line 72:"
echo 'FROM: <origin xyz="0.101 0 -0.0545" rpy="${pi} 0 0" />'
echo 'TO:   <origin xyz="[calibrated values]" rpy="[calibrated values]" />'
echo

echo "STEP 4: Rebuild and test"
echo "----------------------------------------"
echo "# Rebuild robot description"
echo "catkin build chippy_description"
echo
echo "# Test with normal operation"
echo "roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch"
echo

echo "✅ Result: The large offsets should now be much smaller!"
echo
echo "🚀 Ready to start? Run the calibration command above."