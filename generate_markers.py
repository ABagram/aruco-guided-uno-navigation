import cv2
import cv2.aruco as aruco
import numpy as np

# 1. Define the dictionary and parameters
dictionary = aruco.getPredefinedDictionary(aruco.DICT_6X6_250)

# 2. Define size of the marker image in pixels
marker_size = 700 

# 3. Generate and save markers for IDs 1, 2, and 3
for id in [1, 2, 3]:
    # Generate the marker image
    marker_image = aruco.generateImageMarker(dictionary, id, marker_size)
    
    # Add a border (optional, but helps detection)
    padded_image = np.pad(marker_image, pad_width=20, mode='constant', constant_values=255)
    
    filename = f"aruco_marker_id_{id}.png"
    cv2.imwrite(filename, padded_image)
    print(f"Saved {filename}")

# After running this script, you will have three PNG files.
# Print these at your desired physical size (you set 5cm, or ARUCO_SIZE_M = 0.05).