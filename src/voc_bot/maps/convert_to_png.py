import cv2
import os

def convert_pgm_to_png():
    # Input map file path
    path = os.path.expanduser('~/voc_amr_ws/src/voc_bot/maps/map_z_speed_005.pgm')
    
    # CORRECTED: Changed extension from .pgm to .png
    output = os.path.expanduser('~/voc_amr_ws/src/voc_bot/maps/maps_to_png/map_z_speed_005.png')

    if os.path.exists(path):
        # FIX: Added cv2.IMREAD_GRAYSCALE (or 0) to force a single-channel gray image load
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        
        # Ensure the destination folder exists before writing
        os.makedirs(os.path.dirname(output), exist_ok=True)
        
        # Write out the clean PNG file
        cv2.imwrite(output, img)
        print(f"✅ Conversion successful: {output}")
    else:
        print(f"❌ Error: {path} not found.")

if __name__ == "__main__":
    convert_pgm_to_png()