import cv2
from dora import Node
import pyarrow as pa
import numpy as np


area_points = [[444, 239], [323, 240], [204, 248], 
               [209, 377], [332, 370], [452, 356]]

def locate_point(centers):
    # calculate the nearest point of every center
    min_indexes = []
    for c in centers:
        distances = np.linalg.norm(np.array(area_points) - np.array(c), axis=1)
        min_index = np.argmin(distances)
        min_indexes.append(min_index)
    return min_indexes

def get_avg_depth(depth_img, center, size=5):
    # calculate avg depth of the surrounding pixels
    x, y = center
    h, w = depth_img.shape
    x1 = max(0, x - size // 2)
    x2 = min(w, x + size // 2 + 1)
    y1 = max(0, y - size // 2)
    y2 = min(h, y + size // 2 + 1)
    region = depth_img[y1:y2, x1:x2]
    valid_pixels = region[region > 0]
    if valid_pixels.size == 0:
        return 0
    return np.mean(valid_pixels)

def main():
    node = Node()
    pa.array([])
    detecting = False
    for event in node:
        if event["type"] == "INPUT":
            event_id = event["id"]
            if event_id == "bottle_id" and not detecting:
                detecting = True
                bottle_id = event["value"].to_numpy()[0]
                node.send_output("request", pa.array([]))
            elif event_id == "response" and detecting:
                value = event["value"].to_numpy(zero_copy_only=False)[0]
                metadata = event["metadata"]
                depth_img_raw = np.array(value["depth"])
                width = metadata.get("width", 640)
                height = metadata.get("height", 480)

                depth_img_raw = depth_img_raw.reshape((height, width))
                mask = np.logical_and(depth_img_raw >= 0.24, depth_img_raw <= 0.27)
                depth_img_binary = np.zeros_like(depth_img_raw, dtype=np.uint8)
                depth_img_binary[mask] = 255

                contours, _ = cv2.findContours(depth_img_binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                centers = []
                for cnt in contours:
                    area = cv2.contourArea(cnt)
                    if area < 50:
                        continue
                    (x, y), radius = cv2.minEnclosingCircle(cnt)
                    center = (int(x), int(y))
                    centers.append(center)
                
                detected_ids = locate_point(centers)
                if bottle_id not in detected_ids:
                    print("Bottle not detected.")
                    node.send_output("bottle_not_found", pa.array([]))
                    detecting = False
                    continue
                bottle_index = detected_ids.index(bottle_id)
                bottle_center = centers[bottle_index]
                bottle_depth = get_avg_depth(depth_img_raw, bottle_center, size=5)
                bottle_info = {
                    "center": bottle_center,
                    "depth": bottle_depth,
                }

                node.send_output("deproject", pa.array([bottle_info]))
                while True:
                    event = node.next()
                    if event and event["id"] == "XYZ":
                        XYZ = event["value"].to_numpy()
                        break
                
                data = {
                    "bottle_id": bottle_id,
                    "XYZ": XYZ.tolist(),
                }
                node.send_output("bottle_pos", pa.array([data]))
                detecting = False


if __name__ == "__main__":
    main()
