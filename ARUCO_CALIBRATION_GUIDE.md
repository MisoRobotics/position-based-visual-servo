# ArUco Checkerboard Camera Calibration Guide

This guide walks you through calibrating your camera using an ArUco checkerboard pattern, which is more robust than traditional checkerboards.

## Quick Start

```bash
cd /home/flippy/releases/develop/src/position-based-visual-servo
python3 aruco_checkerboard_calibrator.py
```

## Step-by-Step Process

### 1. Generate the Calibration Board
- Run the calibrator script and select option 1
- This creates `aruco_checkerboard.png`
- **Print this image at actual size** (no scaling!)
- Mount on a flat, rigid surface (foam board works well)

### 2. Capture Calibration Images
- Run option 2 in the calibrator
- Move the printed board to different positions:
  - Different distances from camera
  - Various angles and orientations
  - Cover all areas of the camera's field of view
  - Include some tilted views

**Image Capture Tips:**
- Use good, even lighting
- Ensure the board is flat (no wrinkles or bends)
- Board should fill 1/4 to 3/4 of the image
- Capture 15-30 good images for best results
- Green text = good detection, Red = poor detection

### 3. Calibrate Camera
- Run option 3 to perform calibration
- The system will calculate camera intrinsics and distortion
- Lower reprojection error = better calibration (< 1.0 pixel is good)

### 4. Test Results
- Run option 4 to see before/after undistortion
- Check that straight lines appear straight in undistorted image

## Board Specifications

**Default Configuration:**
- 5x7 squares (35 squares total)
- Square size: 40mm x 40mm
- ArUco marker size: 30mm x 30mm
- ArUco dictionary: DICT_6X6_250

**Physical Requirements:**
- Print at actual size (check with ruler)
- Mount on rigid, flat surface
- Ensure good contrast (black/white)
- Avoid reflections and shadows

## Output Files

The calibration creates:
- `calibration_data/camera_calibration.npz` - Main calibration file
- `bin/camera_matrix.npz` - Compatible with existing pose publisher
- `calibration_data/calibration_report.json` - Detailed calibration info
- `calibration_data/captured_images/` - All captured images

## Troubleshooting

### Poor Detection
- Improve lighting (avoid shadows/glare)
- Check board is printed at correct size
- Ensure board is completely flat
- Try different camera positions

### High Reprojection Error (> 2 pixels)
- Capture more images from different angles
- Check board physical dimensions
- Ensure camera is in focus
- Remove blurry or poorly detected images

### Board Not Detected
- Verify ArUco dictionary matches (DICT_6X6_250)
- Check lighting conditions
- Ensure sufficient contrast
- Board may be too far or too close

## Advanced Options

### Custom Board Size
Edit the calibrator script to change:
```python
self.squares_x = 5      # Number of squares in X
self.squares_y = 7      # Number of squares in Y
self.square_length = 0.04   # Square size in meters
self.marker_length = 0.03   # Marker size in meters
```

### Different ArUco Dictionary
Change the dictionary type:
```python
self.aruco_dict_type = aruco.DICT_4X4_250  # or other dictionary
```

## Integration with Pose Publisher

After calibration, your `pbvs_pose_publisher.py` will automatically use the new calibration from `bin/camera_matrix.npz`.

The calibration provides:
- **Camera matrix (K)**: Internal camera parameters
- **Distortion coefficients**: Lens distortion correction
- Both are essential for accurate pose estimation

## Quality Guidelines

**Good Calibration Indicators:**
- Reprojection error < 1.0 pixel
- 15+ images used
- Images from varied positions/angles
- Straight lines appear straight after undistortion

**Poor Calibration Indicators:**
- Reprojection error > 2.0 pixels
- Few images (< 10)
- All images from similar positions
- Visible distortion remains after correction

## Comparison: ArUco vs Traditional Checkerboard

**ArUco Checkerboard Advantages:**
- ✅ Robust corner detection
- ✅ Handles partial occlusion
- ✅ Unique marker identification
- ✅ Better pose estimation
- ✅ Works in various lighting

**Traditional Checkerboard:**
- ❌ Sensitive to lighting
- ❌ Requires full board visibility
- ❌ Corner detection can fail
- ❌ No unique identification