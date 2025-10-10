#!/bin/bash

# Manual Hand-Eye Calibration Test Script
echo "=========================================="
echo "   🤖 MANUAL HAND-EYE CALIBRATION TEST"
echo "=========================================="
echo

echo "🎯 This tests the new manual calibration workflow:"
echo
echo "📋 What will happen:"
echo "1. Script starts camera and shows live view"
echo "2. You manually move robot gripper to different poses"
echo "3. When marker is visible, press ENTER in terminal to capture"
echo "4. Repeat for 20+ poses to collect calibration data"
echo "5. Hand-eye calibration runs automatically when enough data collected"
echo

echo "🤖 Manual Calibration Workflow:"
echo "   Terminal: Shows prompts and instructions"
echo "   Camera Window: Shows live camera feed with marker detection"
echo "   Your Job: Move robot → Press ENTER → Move robot → Press ENTER..."
echo

echo "🚀 Ready to test manual calibration mode?"
echo "   Run: roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch calibration_mode:=true"
echo
echo "📝 Expected interaction:"
echo "   📹 Marker detected! Current observations: 0/20"
echo "   🤖 Move robot to next pose, then press ENTER to capture: [PRESS ENTER]"
echo "   ✅ Captured observation 1"
echo "   📹 Marker detected! Current observations: 1/20"
echo "   🤖 Move robot to next pose, then press ENTER to capture: [PRESS ENTER]"
echo "   ✅ Captured observation 2"
echo "   ... (repeat) ..."
echo

echo "✨ New Features:"
echo "   ✅ Full manual control over when to capture data"
echo "   ✅ Clear terminal prompts for each step"
echo "   ✅ Real-time camera feedback"
echo "   ✅ Proper hand-eye calibration with cv2.calibrateHandEye()"
echo "   ✅ URDF-ready output format"