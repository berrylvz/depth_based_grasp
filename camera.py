import os
import cv2
import numpy as np
import pyarrow as pa
from dora import Node

CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_INDEX = int(os.getenv("CAMERA_INDEX", 8))
video_capture = cv2.VideoCapture(CAMERA_INDEX)
video_capture.set(cv2.CAP_PROP_FRAME_WIDTH, CAMERA_WIDTH)
video_capture.set(cv2.CAP_PROP_FRAME_HEIGHT, CAMERA_HEIGHT)

def main():
    pa.array([])
    node = Node()
    for event in node:
        if event["type"] == "INPUT" and event["id"] == "tick":
            ret, frame = video_capture.read()
            if ret:
                frame = cv2.resize(frame, (CAMERA_WIDTH, CAMERA_HEIGHT))
            else:
                continue
            node.send_output("img", pa.array(frame.ravel()), metadata={"width": CAMERA_WIDTH, "height": CAMERA_HEIGHT})
    video_capture.release()


if __name__ == "__main__":
    main()
