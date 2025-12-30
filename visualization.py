import rerun as rr
from dora import Node
import pyarrow as pa
import cv2
import numpy as np

rr.init("visualization", spawn=True)

def main():
    node = Node()
    pa.array([])
    for event in node:
        if event["type"] == "INPUT":
            event_id = event["id"]
            if event_id == "img1":
                value = event["value"].to_numpy(zero_copy_only=False)[0]
                metadata = event["metadata"]
                color_image = np.array(value["color"])
                depth_image = np.array(value["depth"])

                width = metadata.get("width", 640)
                height = metadata.get("height", 480)

                img = color_image.reshape((height, width, 3))
                img = img[:, :, ::-1]
                rr.log("realsense/image", rr.Image(img))

                depth = depth_image.reshape((height, width))
                depth_vis = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth, alpha=255 / 0.4), 
                    cv2.COLORMAP_JET
                )
                rr.log("realsense/depth", rr.Image(depth_vis, color_model="BGR"))
            elif event_id == "img2":
                value = event["value"].to_numpy()
                metadata = event["metadata"]
                height = metadata["height"]
                width = metadata["width"]
                img = value.reshape((height, width, 3))
                img = img[:, :, ::-1]
                rr.log("camera/img", rr.Image(img))
            else:
                continue

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"Visualization node error: {e}")
    