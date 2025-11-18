# RealSense Depth Camera Integration for ArUco Marker Detection

## Overview
The enhanced PBVS script (`PBVS_realsense.py`) integrates Intel RealSense depth cameras to provide more accurate 3D position detection of ArUco markers.

## Installation

### 1. Install pyrealsense2
```bash
pip install pyrealsense2
```

### 2. Install RealSense SDK (if not already installed)
```bash
# On Ubuntu/Debian
sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
sudo add-apt-repository "deb https://librealsense.sf.net/Debian/apt-repo $(lsb_release -cs) main" -u
sudo apt-get install librealsense2-dkms librealsense2-utils librealsense2-dev
```

## Usage

### Basic Usage (Standard Camera)
```bash
# Use standard camera (same as original PBVS.py)
python PBVS_realsense.py
```

### RealSense Camera Usage
```bash
# Use RealSense depth camera for enhanced position detection
python PBVS_realsense.py --use_realsense

# Use RealSense with GUI
python PBVS_realsense.py --use_realsense --show_gui

# Use depth-only positioning (experimental)
python PBVS_realsense.py --use_realsense --depth_only

# Use with charts
python PBVS_realsense.py --use_realsense --show_charts
```

## Features

### Enhanced 3D Position Detection
- **Direct depth measurement**: Get actual distance to marker from depth sensor
- **Improved Z-axis accuracy**: Much more reliable depth estimation compared to stereo vision
- **Depth-enhanced pose**: Combines traditional ArUco pose estimation with depth data

### Visualization
- **Depth colormap**: Visual representation of the depth image
- **Real-time depth values**: Display depth at marker center
- **Enhanced position feedback**: More accurate position tracking

### Modes of Operation

1. **Standard Mode**: Traditional ArUco detection without depth enhancement
2. **RealSense Enhanced Mode**: ArUco detection enhanced with depth information
3. **Depth-Only Mode**: Position estimation primarily from depth data

## Technical Details

### Coordinate System Conversion
The script handles conversion between:
- RealSense coordinate system (x=right, y=down, z=forward)  
- Camera coordinate system (x=right, y=up, z=backward)

### Depth Enhancement Algorithm
1. Detect ArUco marker corners using standard OpenCV ArUco detection
2. Calculate marker center from corner coordinates
3. Sample depth value at marker center
4. Convert 2D pixel + depth to 3D world coordinates
5. Enhance or replace pose estimation with depth-based position

### Camera Intrinsics
The script automatically extracts camera intrinsic parameters from the RealSense camera, eliminating the need for manual camera calibration files when using RealSense.

## Advantages of Using Depth Camera

1. **Better Accuracy**: Direct 3D measurements vs. estimated distances
2. **Robust Performance**: Works in various lighting conditions
3. **Real-time Depth**: Instant depth information for all pixels
4. **Reduced Calibration**: Built-in camera calibration from RealSense
5. **Multi-modal Data**: Both RGB and depth streams available

## Troubleshooting

### Common Issues

1. **pyrealsense2 Import Error**
   ```bash
   pip install pyrealsense2
   ```

2. **Camera Not Found**
   - Check USB connection
   - Verify camera permissions
   - Try different USB ports (preferably USB 3.0)

3. **Depth Data Quality**
   - Ensure adequate lighting
   - Check for reflective surfaces that might interfere with depth sensing
   - Maintain reasonable distance from marker (0.3m - 3m typically works best)

### Optimal Setup
- Use good lighting conditions
- Place marker on non-reflective surface
- Maintain distance between 0.5m - 2m from camera
- Ensure marker is not too small relative to the camera resolution

## Configuration Options

You can modify these parameters in the script:
- `MARKER_SIZE`: Size of your ArUco marker in millimeters
- `depth_weight`: Blending factor for depth-enhanced positioning (0.7 default)
- Stream resolution: Currently set to 640x480, can be increased for better accuracy

## Integration with Existing Workflow

The enhanced script maintains compatibility with your existing workflow:
- Same marker detection and pose estimation algorithms
- Compatible with existing camera calibration files
- Same output format and data structures
- Backward compatible with standard cameras