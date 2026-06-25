import os
import cv2
import yaml
import numpy as np
import matplotlib.pyplot as plt

def calculate_slam_map_area():
    # 1. Define file paths
    yaml_path = '/home/try/voc_amr_ws/src/evaluation/maps/my_speed2_N02new2.yaml'
    pgm_path = '/home/try/voc_amr_ws/src/evaluation/maps/my_speed2_N02new2.pgm'
    
    if not os.path.exists(yaml_path) or not os.path.exists(pgm_path):
        print("Error: Missing map files! Check paths.")
        return

    # Load original map image
    map_image = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)

    # 2. REMAIN AT DEFAULT 0.05 METERS RESOLUTION
    resolution = 0.05

    # 3. Filter and isolate the free space floor pixels
    # ROS maps: 254-255 = Free space (White), everything else is wall or unknown
    floor_mask = (map_image >= 250).astype(np.uint8)
    free_space_pixels = np.sum(floor_mask == 1)

    # 4. Calculate physical area in square meters
    area_per_pixel = resolution ** 2
    mapped_area = free_space_pixels * area_per_pixel

    print("\n==========================================")
    print(f"Map Resolution:   {resolution} m/pixel")
    print(f"Total White Pixels counted: {free_space_pixels}")
    print(f"CALCULATED SLAM MAP AREA: {mapped_area:.4f} m^2")
    print("==========================================")

    # --- VISUAL BREAKDOWN ---
    print("\nGenerating SLAM area visualization image...")
    fig, axes = plt.subplots(1, 2, figsize=(10, 5))
    
    # Left plot: Original SLAM Map (.pgm)
    axes[0].imshow(map_image, cmap='gray')
    axes[0].set_title("Original SLAM Map (.pgm)")
    axes[0].axis('off')

    # Right plot: Counted Floor Area (Blue Section)
    axes[1].imshow(floor_mask, cmap='Blues')
    axes[1].set_title(f"Counted Floor Area (Blue Section)\nArea: {mapped_area:.2f} m²")
    axes[1].axis('off')

    plt.tight_layout()
    
    # Save a physical snapshot copy to your script directory
    output_img = '/home/try/voc_amr_ws/src/evaluation/scripts/slam_area_counted.png'
    plt.savefig(output_img, dpi=300)
    print(f"Visual breakdown successfully saved to: {output_img}")
    
    # Show the interactive plot window on screen
    plt.show()

if __name__ == "__main__":
    calculate_slam_map_area()