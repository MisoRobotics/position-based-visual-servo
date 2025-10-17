#!/usr/bin/env python3

import cv2
import cv2.aruco as aruco
import numpy as np
import os

def generate_aruco_markers():
    """Generate ArUco markers from different dictionaries for comparison"""
    
    # Dictionaries to generate markers from
    dictionaries = [
        ("DICT_4X4_50", aruco.DICT_4X4_50),
        ("DICT_4X4_100", aruco.DICT_4X4_100), 
        ("DICT_4X4_250", aruco.DICT_4X4_250),
        ("DICT_5X5_50", aruco.DICT_5X5_50),
        ("DICT_5X5_250", aruco.DICT_5X5_250),
        ("DICT_6X6_50", aruco.DICT_6X6_50),
        ("DICT_6X6_250", aruco.DICT_6X6_250),
        ("DICT_ARUCO_ORIGINAL", aruco.DICT_ARUCO_ORIGINAL),
    ]
    
    marker_size = 200  # pixels
    marker_ids = [0, 1, 2, 5, 10]  # Generate these IDs for each dictionary
    
    # Create output directory
    output_dir = "generated_markers"
    os.makedirs(output_dir, exist_ok=True)
    
    print(f"Generating ArUco markers in '{output_dir}' directory...")
    print("=" * 60)
    
    for dict_name, dict_type in dictionaries:
        print(f"Generating markers for {dict_name}...")
        
        # Get the dictionary
        aruco_dict = aruco.getPredefinedDictionary(dict_type)
        
        # Create directory for this dictionary
        dict_dir = os.path.join(output_dir, dict_name)
        os.makedirs(dict_dir, exist_ok=True)
        
        for marker_id in marker_ids:
            try:
                # Generate marker
                marker_img = aruco.generateImageMarker(aruco_dict, marker_id, marker_size)
                
                # Save marker
                filename = f"marker_{marker_id}.png"
                filepath = os.path.join(dict_dir, filename)
                cv2.imwrite(filepath, marker_img)
                
                print(f"  Created: {dict_name}/marker_{marker_id}.png")
                
            except Exception as e:
                print(f"  Error creating marker {marker_id} for {dict_name}: {e}")
        
        # Also create a combined image with all markers
        try:
            combined_height = marker_size
            combined_width = marker_size * len(marker_ids)
            combined_img = np.ones((combined_height, combined_width), dtype=np.uint8) * 255
            
            for i, marker_id in enumerate(marker_ids):
                marker_img = aruco.generateImageMarker(aruco_dict, marker_id, marker_size)
                x_start = i * marker_size
                x_end = x_start + marker_size
                combined_img[:, x_start:x_end] = marker_img
            
            combined_filepath = os.path.join(dict_dir, "all_markers.png")
            cv2.imwrite(combined_filepath, combined_img)
            print(f"  Created: {dict_name}/all_markers.png")
            
        except Exception as e:
            print(f"  Error creating combined image for {dict_name}: {e}")
    
    print("=" * 60)
    print("Done! Check the generated markers and compare with your physical markers.")
    print("Look for:")
    print("- Same grid size (4x4, 5x5, 6x6, etc.)")
    print("- Same pattern for the same ID numbers")
    print("- Same black border structure")

if __name__ == "__main__":
    generate_aruco_markers()