#!/usr/bin/env python3

import cv2
import cv2.aruco as aruco
import numpy as np

def test_aruco_dictionaries(image_path_or_camera=0):
    """Test different ArUco dictionaries to see which one detects your markers"""
    
    # List of common ArUco dictionaries to test
    dictionaries_to_test = [
        ("DICT_4X4_50", aruco.DICT_4X4_50),
        ("DICT_4X4_100", aruco.DICT_4X4_100),
        ("DICT_4X4_250", aruco.DICT_4X4_250),
        ("DICT_4X4_1000", aruco.DICT_4X4_1000),
        ("DICT_5X5_50", aruco.DICT_5X5_50),
        ("DICT_5X5_100", aruco.DICT_5X5_100),
        ("DICT_5X5_250", aruco.DICT_5X5_250),
        ("DICT_5X5_1000", aruco.DICT_5X5_1000),
        ("DICT_6X6_50", aruco.DICT_6X6_50),
        ("DICT_6X6_100", aruco.DICT_6X6_100),
        ("DICT_6X6_250", aruco.DICT_6X6_250),
        ("DICT_6X6_1000", aruco.DICT_6X6_1000),
        ("DICT_7X7_50", aruco.DICT_7X7_50),
        ("DICT_7X7_100", aruco.DICT_7X7_100),
        ("DICT_7X7_250", aruco.DICT_7X7_250),
        ("DICT_7X7_1000", aruco.DICT_7X7_1000),
        ("DICT_ARUCO_ORIGINAL", aruco.DICT_ARUCO_ORIGINAL),
    ]
    
    # Read image or use camera
    if isinstance(image_path_or_camera, str):
        # Load from file
        frame = cv2.imread(image_path_or_camera)
        if frame is None:
            print(f"Could not load image: {image_path_or_camera}")
            return
        use_camera = False
    else:
        # Use camera
        cap = cv2.VideoCapture(image_path_or_camera)
        if not cap.isOpened():
            print(f"Could not open camera {image_path_or_camera}")
            return
        ret, frame = cap.read()
        if not ret:
            print("Could not read frame from camera")
            cap.release()
            return
        use_camera = True
    
    # Convert to grayscale
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    
    print("Testing ArUco dictionaries...")
    print("=" * 60)
    
    results = []
    
    for dict_name, dict_type in dictionaries_to_test:
        # Get the dictionary
        aruco_dict = aruco.getPredefinedDictionary(dict_type)
        
        # Create detector parameters
        try:
            # For newer OpenCV versions (4.7+)
            parameters = aruco.DetectorParameters()
            detector = aruco.ArucoDetector(aruco_dict, parameters)
            corners, ids, rejected = detector.detectMarkers(gray)
        except AttributeError:
            # For older OpenCV versions
            parameters = aruco.DetectorParameters_create()
            corners, ids, rejected = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)
        
        # Check results
        if ids is not None and len(ids) > 0:
            detected_ids = ids.flatten().tolist()
            results.append((dict_name, detected_ids, len(corners)))
            print(f"✓ {dict_name:<20} - Found {len(detected_ids)} markers: {detected_ids}")
        else:
            print(f"✗ {dict_name:<20} - No markers detected")
    
    print("=" * 60)
    
    if results:
        print("\nSUMMARY:")
        print("Dictionaries that detected markers:")
        for dict_name, detected_ids, count in results:
            print(f"  {dict_name}: {count} markers with IDs {detected_ids}")
        
        print(f"\nRECOMMENDATION:")
        if len(results) == 1:
            print(f"Use: {results[0][0]}")
        else:
            print("Multiple dictionaries detected markers. Choose based on:")
            print("- Which one detects all your expected markers")
            print("- The grid size that matches your physical markers")
            print("- The ID range you need")
    else:
        print("No markers detected with any dictionary!")
        print("Possible issues:")
        print("- Markers might be too small, blurry, or poorly lit")
        print("- Image quality might be poor")
        print("- Markers might be custom/non-standard")
        print("- Camera focus or exposure issues")
    
    # Cleanup
    if use_camera:
        cap.release()

if __name__ == "__main__":
    import sys
    
    print("ArUco Dictionary Tester")
    print("Usage:")
    print("  python test_aruco_dictionaries.py                    # Use camera")
    print("  python test_aruco_dictionaries.py /path/to/image.jpg # Use image file")
    print()
    
    if len(sys.argv) > 1:
        # Use provided image file
        test_aruco_dictionaries(sys.argv[1])
    else:
        # Use camera
        test_aruco_dictionaries(0)