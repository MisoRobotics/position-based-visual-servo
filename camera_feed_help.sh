#!/bin/bash

# Camera Feed Viewer Script
echo "=========================================="
echo "   📺 CAMERA FEED VIEWING OPTIONS"
echo "=========================================="
echo

echo "Now both calibration scripts publish camera images to /pbvs/camera_image"
echo "You can view the camera feed in several ways:"
echo

echo "🔹 Option 1: RViz (Recommended)"
echo "   1. Open RViz: rviz"
echo "   2. Add → Image → Topic: /pbvs/camera_image"
echo "   3. You'll see live camera feed with ArUco marker overlays"
echo

echo "🔹 Option 2: image_view (Simple viewer)"
echo "   rosrun image_view image_view image:=/pbvs/camera_image"
echo

echo "🔹 Option 3: Check if topic is publishing"
echo "   rostopic hz /pbvs/camera_image"
echo "   rostopic info /pbvs/camera_image"
echo

echo "🔹 Option 4: Command line preview"
echo "   rostopic echo /pbvs/camera_image | head -20"
echo

echo "=========================================="
echo "   🎯 CALIBRATION WITH CAMERA FEED"
echo "=========================================="
echo

echo "✨ Enhanced Features:"
echo "   ✅ Live camera feed published to /pbvs/camera_image"
echo "   ✅ ArUco marker detection overlays"
echo "   ✅ Coordinate axes drawn on detected markers"
echo "   ✅ Same topic as pbvs_pose_publisher for consistency"
echo

echo "🚀 To start calibration with camera feed:"
echo "   roslaunch position_based_visual_servo pbvs_with_basket_spawner.launch calibration_mode:=true"
echo

echo "📺 Then in another terminal, view the feed:"
echo "   rviz  (then add Image display with /pbvs/camera_image topic)"
echo

echo "🎯 Now you can see exactly what the camera detects during calibration!"