import cv2
import numpy as np
import os
import sys

BASE = "/home/aylin/px4/Tools/simulation/gz/models"

def main():
    if not hasattr(cv2, "aruco"):
        print("HATA: OpenCV aruco modulu yok.")
        sys.exit(1)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

    canvas_size = 2200
    marker_size = 1200   # ortadaki marker boyutu
    offset = (canvas_size - marker_size) // 2

    for i in range(1, 7):
        marker = cv2.aruco.generateImageMarker(dictionary, i, marker_size)

        canvas = np.full((canvas_size, canvas_size), 255, dtype=np.uint8)
        canvas[offset:offset+marker_size, offset:offset+marker_size] = marker

        out_path = os.path.join(
            BASE,
            f"qr_marker_{i}",
            "materials",
            "textures",
            f"qr_{i}.png"
        )
        os.makedirs(os.path.dirname(out_path), exist_ok=True)
        cv2.imwrite(out_path, canvas)

        print("Yazildi:", out_path, "marker id =", i)

if __name__ == "__main__":
    main()