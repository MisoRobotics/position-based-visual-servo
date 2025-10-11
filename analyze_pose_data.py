#!/usr/bin/env python3

import json
import sys
import os
import glob
from datetime import datetime
import matplotlib.pyplot as plt
import numpy as np

def analyze_pose_data(filepath):
    """Analyze pose validation data from JSON file"""
    
    try:
        with open(filepath, 'r') as f:
            data = json.load(f)
    except Exception as e:
        print(f"❌ Error loading data: {e}")
        return
    
    measurements = data.get('measurements', [])
    if not measurements:
        print("❌ No measurements found in data file")
        return
    
    print("="*60)
    print(f"📊 POSE VALIDATION ANALYSIS")
    print("="*60)
    print(f"Data file: {os.path.basename(filepath)}")
    print(f"Collection date: {data['collection_info']['collection_date']}")
    print(f"Total measurements: {len(measurements)}")
    print()
    
    # Extract data for analysis
    measured_distances = []
    calculated_distances = []
    errors_mm = []
    errors_percent = []
    
    for i, measurement in enumerate(measurements, 1):
        measured_mm = measurement['measured_distance_mm']
        calculated_mm = measurement['analysis']['calculated_distance_mm']
        error_mm = measurement['analysis']['distance_error_mm']
        error_percent = measurement['analysis']['distance_error_percent']
        
        measured_distances.append(measured_mm)
        calculated_distances.append(calculated_mm)
        errors_mm.append(error_mm)
        errors_percent.append(error_percent)
        
        print(f"Measurement {i:2d}: {measured_mm:6.1f}mm → {calculated_mm:6.1f}mm "
              f"(Error: {error_mm:+6.1f}mm, {error_percent:+5.1f}%)")
    
    # Calculate statistics
    mean_error_mm = np.mean(errors_mm)
    std_error_mm = np.std(errors_mm)
    max_error_mm = np.max(np.abs(errors_mm))
    mean_error_percent = np.mean(errors_percent)
    std_error_percent = np.std(errors_percent)
    
    print("\n" + "="*40)
    print("📈 STATISTICS")
    print("="*40)
    print(f"Mean error:     {mean_error_mm:+6.1f} ± {std_error_mm:.1f} mm")
    print(f"Mean error (%): {mean_error_percent:+6.1f} ± {std_error_percent:.1f} %")
    print(f"Max abs error:  {max_error_mm:6.1f} mm")
    print(f"Distance range: {min(measured_distances):.0f} - {max(measured_distances):.0f} mm")
    
    # Assessment
    print("\n" + "="*40)
    print("🎯 ASSESSMENT")
    print("="*40)
    
    if max_error_mm < 10:
        print("✅ Excellent accuracy (max error < 10mm)")
    elif max_error_mm < 25:
        print("✅ Good accuracy (max error < 25mm)")
    elif max_error_mm < 50:
        print("⚠️  Moderate accuracy (max error < 50mm)")
    else:
        print("❌ Poor accuracy (max error ≥ 50mm)")
    
    if abs(mean_error_mm) < 5:
        print("✅ No significant systematic bias")
    else:
        print(f"⚠️  Systematic bias detected: {mean_error_mm:+.1f}mm")
    
    # Create plots if matplotlib is available
    try:
        create_plots(measured_distances, calculated_distances, errors_mm, errors_percent, filepath)
    except ImportError:
        print("\n📊 Install matplotlib for visualization: pip install matplotlib")
    except Exception as e:
        print(f"\n⚠️  Could not create plots: {e}")

def create_plots(measured, calculated, errors_mm, errors_percent, filepath):
    """Create analysis plots"""
    
    fig, ((ax1, ax2), (ax3, ax4)) = plt.subplots(2, 2, figsize=(12, 10))
    
    # Plot 1: Measured vs Calculated
    ax1.scatter(measured, calculated, alpha=0.7)
    min_val = min(min(measured), min(calculated))
    max_val = max(max(measured), max(calculated))
    ax1.plot([min_val, max_val], [min_val, max_val], 'r--', label='Perfect accuracy')
    ax1.set_xlabel('Measured Distance (mm)')
    ax1.set_ylabel('Calculated Distance (mm)')
    ax1.set_title('Measured vs Calculated Distance')
    ax1.legend()
    ax1.grid(True, alpha=0.3)
    
    # Plot 2: Error vs Distance
    ax2.scatter(measured, errors_mm, alpha=0.7)
    ax2.axhline(y=0, color='r', linestyle='--', label='No error')
    ax2.set_xlabel('Measured Distance (mm)')
    ax2.set_ylabel('Error (mm)')
    ax2.set_title('Distance Error vs Measured Distance')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    
    # Plot 3: Error histogram
    ax3.hist(errors_mm, bins=max(5, len(errors_mm)//3), alpha=0.7, edgecolor='black')
    ax3.axvline(x=0, color='r', linestyle='--', label='No error')
    ax3.set_xlabel('Error (mm)')
    ax3.set_ylabel('Frequency')
    ax3.set_title('Error Distribution')
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    
    # Plot 4: Percentage error
    ax4.scatter(measured, errors_percent, alpha=0.7)
    ax4.axhline(y=0, color='r', linestyle='--', label='No error')
    ax4.set_xlabel('Measured Distance (mm)')
    ax4.set_ylabel('Error (%)')
    ax4.set_title('Percentage Error vs Distance')
    ax4.legend()
    ax4.grid(True, alpha=0.3)
    
    plt.tight_layout()
    
    # Save plot
    plot_filename = filepath.replace('.json', '_analysis.png')
    plt.savefig(plot_filename, dpi=150, bbox_inches='tight')
    print(f"\n📊 Analysis plots saved to: {plot_filename}")
    
    # Show plot
    plt.show()

def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    
    # Find available data files
    data_files = glob.glob(os.path.join(script_dir, 'pose_validation_data_*.json'))
    
    if not data_files:
        print("❌ No pose validation data files found!")
        print("Run collect_pose_data.py first to collect data.")
        return
    
    # Sort by modification time (newest first)
    data_files.sort(key=os.path.getmtime, reverse=True)
    
    if len(sys.argv) > 1:
        # File specified as argument
        filepath = sys.argv[1]
        if not os.path.exists(filepath):
            print(f"❌ File not found: {filepath}")
            return
    else:
        # Let user choose file
        print("📁 Available data files:")
        for i, filepath in enumerate(data_files):
            filename = os.path.basename(filepath)
            mtime = datetime.fromtimestamp(os.path.getmtime(filepath))
            print(f"  {i+1}. {filename} ({mtime.strftime('%Y-%m-%d %H:%M')})")
        
        if len(data_files) == 1:
            filepath = data_files[0]
            print(f"\n🎯 Using: {os.path.basename(filepath)}")
        else:
            while True:
                try:
                    choice = input(f"\nSelect file (1-{len(data_files)}) or 'q' to quit: ").strip()
                    if choice.lower() == 'q':
                        return
                    
                    choice_idx = int(choice) - 1
                    if 0 <= choice_idx < len(data_files):
                        filepath = data_files[choice_idx]
                        break
                    else:
                        print(f"❌ Please enter a number between 1 and {len(data_files)}")
                except ValueError:
                    print("❌ Please enter a valid number or 'q' to quit")
    
    # Analyze the selected file
    analyze_pose_data(filepath)

if __name__ == '__main__':
    main()