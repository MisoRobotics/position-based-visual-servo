#!/usr/bin/env python3

from aruco_checkerboard_calibrator import ArucoCheckerboardCalibrator
import cv2
import numpy as np

def generate_printer_friendly_board():
    print("Generating Printer-Friendly ArUco Checkerboard")
    print("=" * 50)
    
    # Create calibrator with smaller dimensions
    calibrator = ArucoCheckerboardCalibrator()
    
    # Calculate size that fits on standard paper (A4/Letter)
    # A4: 210mm x 297mm, Letter: 216mm x 279mm
    # Let's target ~180mm x 250mm to leave margins
    
    # For 5x7 board with 25mm squares (instead of 40mm)
    target_square_size_mm = 25  # Smaller squares
    target_marker_size_mm = 18  # Smaller markers
    
    # Update the calibrator parameters
    calibrator.square_length = target_square_size_mm / 1000.0  # Convert to meters
    calibrator.marker_length = target_marker_size_mm / 1000.0  # Convert to meters
    
    # Recreate the board with new dimensions
    calibrator.board = cv2.aruco.CharucoBoard(
        (calibrator.squares_x, calibrator.squares_y),
        calibrator.square_length,
        calibrator.marker_length,
        calibrator.aruco_dict
    )
    
    # Calculate pixel size for printing
    # Assume 300 DPI printing: 1mm = 300/25.4 ≈ 11.8 pixels
    dpi = 300
    mm_to_pixels = dpi / 25.4
    
    square_size_pixels = int(target_square_size_mm * mm_to_pixels)
    border_size_pixels = int(10 * mm_to_pixels)  # 10mm border
    
    # Calculate total board size
    board_width_pixels = calibrator.squares_x * square_size_pixels
    board_height_pixels = calibrator.squares_y * square_size_pixels
    
    # Generate the board
    board_image = calibrator.board.generateImage((board_width_pixels, board_height_pixels))
    
    # Add black border
    final_width = board_width_pixels + (2 * border_size_pixels)
    final_height = board_height_pixels + (2 * border_size_pixels)
    final_image = np.zeros((final_height, final_width), dtype=np.uint8)
    
    # Place board in center
    start_y = border_size_pixels
    end_y = start_y + board_height_pixels
    start_x = border_size_pixels
    end_x = start_x + board_width_pixels
    final_image[start_y:end_y, start_x:end_x] = board_image
    
    # Save the board
    output_file = "aruco_checkerboard_printable.png"
    cv2.imwrite(output_file, final_image)
    
    # Calculate physical dimensions
    total_width_mm = final_width / mm_to_pixels
    total_height_mm = final_height / mm_to_pixels
    
    print(f"✓ Printer-friendly board generated: {output_file}")
    print(f"  Image size: {final_width}x{final_height} pixels")
    print(f"  Physical size: {total_width_mm:.1f}mm x {total_height_mm:.1f}mm")
    print(f"  Square size: {target_square_size_mm}mm x {target_square_size_mm}mm")
    print(f"  Marker size: {target_marker_size_mm}mm x {target_marker_size_mm}mm")
    print(f"  Border: {border_size_pixels}px ({10}mm)")
    print(f"  DPI: {dpi}")
    
    print("\nPAPER COMPATIBILITY:")
    print(f"  A4 paper: 210mm x 297mm - {'✓ FITS' if total_width_mm <= 210 and total_height_mm <= 297 else '✗ TOO BIG'}")
    print(f"  Letter paper: 216mm x 279mm - {'✓ FITS' if total_width_mm <= 216 and total_height_mm <= 279 else '✗ TOO BIG'}")
    
    print("\nPRINTING INSTRUCTIONS:")
    print("1. Print at 100% scale (no scaling, no fit-to-page)")
    print("2. Use 300 DPI print quality for best results")
    print("3. Verify one square measures exactly 25mm x 25mm")
    print("4. If still too big, use the 'Letter size' option below")
    
    return output_file, calibrator

def generate_letter_size_board():
    """Generate an even smaller board that definitely fits on Letter/A4"""
    print("\nGenerating LETTER-SIZE ArUco Checkerboard")
    print("=" * 50)
    
    calibrator = ArucoCheckerboardCalibrator()
    
    # Even smaller dimensions for guaranteed fit
    target_square_size_mm = 20  # 20mm squares
    target_marker_size_mm = 15  # 15mm markers
    
    calibrator.square_length = target_square_size_mm / 1000.0
    calibrator.marker_length = target_marker_size_mm / 1000.0
    
    # Recreate board
    calibrator.board = cv2.aruco.CharucoBoard(
        (calibrator.squares_x, calibrator.squares_y),
        calibrator.square_length,
        calibrator.marker_length,
        calibrator.aruco_dict
    )
    
    # Calculate for 300 DPI
    dpi = 300
    mm_to_pixels = dpi / 25.4
    
    square_size_pixels = int(target_square_size_mm * mm_to_pixels)
    border_size_pixels = int(8 * mm_to_pixels)  # 8mm border
    
    board_width_pixels = calibrator.squares_x * square_size_pixels
    board_height_pixels = calibrator.squares_y * square_size_pixels
    
    # Generate board
    board_image = calibrator.board.generateImage((board_width_pixels, board_height_pixels))
    
    # Add border
    final_width = board_width_pixels + (2 * border_size_pixels)
    final_height = board_height_pixels + (2 * border_size_pixels)
    final_image = np.zeros((final_height, final_width), dtype=np.uint8)
    
    start_y = border_size_pixels
    end_y = start_y + board_height_pixels
    start_x = border_size_pixels
    end_x = start_x + board_width_pixels
    final_image[start_y:end_y, start_x:end_x] = board_image
    
    output_file = "aruco_checkerboard_letter_size.png"
    cv2.imwrite(output_file, final_image)
    
    total_width_mm = final_width / mm_to_pixels
    total_height_mm = final_height / mm_to_pixels
    
    print(f"✓ Letter-size board generated: {output_file}")
    print(f"  Image size: {final_width}x{final_height} pixels")
    print(f"  Physical size: {total_width_mm:.1f}mm x {total_height_mm:.1f}mm")
    print(f"  Square size: {target_square_size_mm}mm x {target_square_size_mm}mm")
    print(f"  Marker size: {target_marker_size_mm}mm x {target_marker_size_mm}mm")
    
    print("\nPAPER COMPATIBILITY:")
    print(f"  A4 paper: 210mm x 297mm - {'✓ FITS' if total_width_mm <= 210 and total_height_mm <= 297 else '✗ TOO BIG'}")
    print(f"  Letter paper: 216mm x 279mm - {'✓ FITS' if total_width_mm <= 216 and total_height_mm <= 279 else '✗ TOO BIG'}")
    
    return output_file, calibrator

def main():
    print("Choose board size:")
    print("1. Standard size (25mm squares) - fits most printers")
    print("2. Letter size (20mm squares) - guaranteed to fit A4/Letter")
    print("3. Both sizes")
    
    choice = input("\nSelect option (1-3): ").strip()
    
    if choice == '1':
        generate_printer_friendly_board()
    elif choice == '2':
        generate_letter_size_board()
    elif choice == '3':
        generate_printer_friendly_board()
        generate_letter_size_board()
    else:
        print("Invalid choice, generating both sizes...")
        generate_printer_friendly_board()
        generate_letter_size_board()
    
    print("\nRECOMMENDATION:")
    print("- Try the standard size first (25mm squares)")
    print("- If it doesn't fit, use the letter size (20mm squares)")
    print("- Smaller squares are still perfectly fine for calibration")
    print("- The important thing is printing at 100% scale!")

if __name__ == "__main__":
    main()