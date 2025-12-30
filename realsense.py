import os
import sys
import numpy as np
import pyarrow as pa
from dora import Node
import pyrealsense2 as rs
import atexit
import cv2


pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)  # depth stream, 30 FPS
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)  # color stream, 30 FPS
profile = pipeline.start(config)
atexit.register(pipeline.stop)
# align depth frame to color frame
align = rs.align(rs.stream.color)

depth_sensor = profile.get_device().first_depth_sensor()
depth_scale = depth_sensor.get_depth_scale()

def main():
    node = Node()
    pa.array([])
    for event in node:
        if event["type"] == "INPUT": 
            event_id = event["id"]
            if event_id == "deproject":
                value = event["value"].to_numpy(zero_copy_only=False)[0]
                X, Y, Z = rs.rs2_deproject_pixel_to_point(
                    depth_intrinsics,
                    value["center"],
                    value["depth"]
                )
                node.send_output("XYZ", pa.array([X, Y, Z]))
                continue
            try:
                frames = pipeline.wait_for_frames()
                aligned_frames = align.process(frames)
                color_frame = aligned_frames.get_color_frame()
                depth_frame = aligned_frames.get_depth_frame()
                if not depth_frame or not color_frame:
                    continue
            except Exception as e:
                print(f"Failed to get frames: {e}")
                continue
            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())
            depth_image = depth_image.astype(np.float64) * depth_scale
            data = {
                "depth": depth_image.ravel(),
            }
            if event_id == "request":
                print("Sending requested image.")
                output_id = "response"
                depth_intrinsics = depth_frame.profile.as_video_stream_profile().intrinsics
            elif event_id == "tick":
                output_id = "img"
                data["color"] = color_image.ravel()
            else:
                continue
            node.send_output(
                output_id, 
                pa.array([data]), 
                metadata={
                    "width": color_frame.get_width(),
                    "height": color_frame.get_height(),
                    "encoding": "bgr8"
                }
            )

    # try:
    #     # get color stream intrinsics
    #     color_profile = profile.get_stream(rs.stream.color).as_video_stream_profile()
    #     color_intrinsics = color_profile.get_intrinsics()
    #     K = np.array([
    #         [color_intrinsics.fx, 0, color_intrinsics.ppx],
    #         [0, color_intrinsics.fy, color_intrinsics.ppy],
    #         [0, 0, 1]
    #     ])
        
    #     # add align process
    #     try:
    #         frames = pipeline.wait_for_frames(100)
    #         aligned_frames = align.process(frames)
    #         depth_frame = aligned_frames.get_depth_frame()
    #         color_frame = aligned_frames.get_color_frame()
    #     except Exception as e:
    #         print(f"Failed to get frames: {e}")
        
    #     depth_sensor = profile.get_device().first_depth_sensor()
    #     depth_scale = depth_sensor.get_depth_scale()
    #     print(f"Depth sensor depth scale: {depth_scale}")

    #     depth_profile = profile.get_stream(rs.stream.depth).as_video_stream_profile()
    #     depth_intrinsics = depth_profile.get_intrinsics()

    #     K = np.array(
    #         [
    #             [depth_intrinsics.fx, 0, depth_intrinsics.ppx],
    #             [0, depth_intrinsics.fy, depth_intrinsics.ppy],
    #             [0, 0, 1],
    #         ]
    #     )
    #     print("intrinsics: ", K)
    # except Exception as e:
    #     print(f"Failed to configure streams: {e}")
    #     try:
    #         pipeline.stop()
    #     except RuntimeError:
    #         pass
    #     return

    # # skip first few frames to let auto-exposure stabilize (optional, but recommended)
    # for _ in range(15):
    #     try:
    #         pipeline.wait_for_frames(1000)
    #     except RuntimeError as e:
    #         print(f"Failed to get frames during warmup: {e}")
    #         return

    # while True:
    #     try:
    #         frames = pipeline.wait_for_frames()
    #         depth_frame = frames.get_depth_frame()
    #     except Exception as e:
    #         print(f"Failed to get frames: {e}")
    #         continue

    #     depth_image_raw = np.asanyarray(depth_frame.get_data())
    #     depth_float_meters = depth_image_raw.astype(np.float64) * depth_scale
    #     mask = np.logical_and(depth_float_meters >= 0.24, depth_float_meters <= 0.26)
    #     binary = np.zeros_like(depth_float_meters, dtype=np.uint8)
    #     binary[mask] = 255
    #     cv2.imwrite("depth_binary.png", binary)
    #     print(binary.shape)

    #     contours, _ = cv2.findContours(
    #         binary, 
    #         cv2.RETR_EXTERNAL, 
    #         cv2.CHAIN_APPROX_SIMPLE
    #     )
    #     vis = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
    #     centers = []
    #     for cnt in contours:
    #         area = cv2.contourArea(cnt)
    #         print(area)
    #         if area < 50:
    #             continue
    #         (x, y), radius = cv2.minEnclosingCircle(cnt)
    #         print(f"Circle center: ({x}, {y}), radius: {radius}")
    #         center = (int(x), int(y))
    #         centers.append(center)
    #         cv2.circle(vis, center, int(radius), (0, 255, 0), 2)
    #         cv2.circle(vis, center, 2, (0, 0, 255), -1)
    #     cv2.imwrite("depth_contours.png", vis)
    #     input("Press Enter to continue...")
            

if __name__ == "__main__":
    main()
