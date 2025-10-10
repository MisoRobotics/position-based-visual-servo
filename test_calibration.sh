#!/bin/bash

# Test script for pbvs_with_basket_spawner.launch calibration mode
# Usage: ./test_calibration.sh

echo "======================================"
echo "   PBVS CALIBRATION MODE TEST"
echo "======================================"
echo

# Check if launch file exists
LAUNCH_FILE="/home/flippy/releases/3.3.8-noetic/src/position-based-visual-servo/launch/pbvs_with_basket_spawner.launch"
if [ ! -f "$LAUNCH_FILE" ]; then
    echo "❌ Launch file not found: $LAUNCH_FILE"
    exit 1
fi

# Check if calibrator script exists
CALIBRATOR_SCRIPT="/home/flippy/releases/3.3.8-noetic/src/position-based-visual-servo/pbvs_camera_calibrator.py"
if [ ! -f "$CALIBRATOR_SCRIPT" ]; then
    echo "❌ Calibrator script not found: $CALIBRATOR_SCRIPT"
    exit 1
fi

# Check if script is executable
if [ ! -x "$CALIBRATOR_SCRIPT" ]; then
    echo "❌ Calibrator script is not executable"
    echo "   Run: chmod +x $CALIBRATOR_SCRIPT"
    exit 1
fi

echo "✅ Launch file found: $LAUNCH_FILE"
echo "✅ Calibrator script found: $CALIBRATOR_SCRIPT"
echo "✅ Script is executable"
echo

echo "🔧 Test Commands:"
echo
echo "1. Normal operation (current behavior):"
echo "   roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch"
echo
echo "2. Calibration mode (new feature):"
echo "   roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch calibration_mode:=true"
echo
echo "📋 In calibration mode:"
echo "   - Same camera selection interface as normal operation"
echo "   - Focuses on fryer_3_right_slot calibration"
echo "   - Saves results to ~/fryer_3_right_calibration.yaml"
echo "   - basket_spawner still runs for reference"
echo
echo "🎯 Ready to test! Choose option 2 for calibration."