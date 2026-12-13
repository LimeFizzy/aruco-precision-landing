#!/usr/bin/env python3
"""Reads the Gazebo down-camera and the drone's true position, detects the
ArUco marker and streams the result to trials.py over UDP (127.0.0.1:5005).
Run with the SYSTEM python3 (it needs Gazebo's Python bindings)."""
import argparse
import json
import socket
import threading
import time

import cv2
import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

ap = argparse.ArgumentParser()
ap.add_argument("--image", required=True, help="Gazebo image topic")
ap.add_argument("--info", required=True, help="Gazebo camera_info topic")
ap.add_argument("--world", default="aruco")
ap.add_argument("--drone", default="x500_mono_cam_down_0")
ap.add_argument("--show", action="store_true", help="show the camera window")
args = ap.parse_args()

# The marker's dictionary is detected automatically on the first frames.
DICT_NAMES = ["DICT_4X4_1000", "DICT_5X5_1000", "DICT_6X6_1000",
              "DICT_7X7_1000", "DICT_ARUCO_ORIGINAL"]
DETECTORS = [(n, cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, n)),
    cv2.aruco.DetectorParameters())) for n in DICT_NAMES]

lock = threading.Lock()
state = {"seen": False, "t_img": 0.0, "du": 0.0, "dv": 0.0,
         "fx": None, "fy": None, "gt": None}
K = None
locked_dict = None
show_frame = None


def on_info(msg):
    global K
    k = list(msg.intrinsics.k)
    if len(k) == 9 and k[0] > 0:
        K = k  # [fx 0 cx, 0 fy cy, 0 0 1]


def on_pose(msg):
    for p in msg.pose:
        if p.name == args.drone:
            with lock:
                state["gt"] = [p.position.x, p.position.y, p.position.z]
            return


def on_image(msg):
    global locked_dict, show_frame
    if K is None or msg.width == 0:
        return
    ch = len(msg.data) // (msg.width * msg.height)
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, ch)
    gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) if ch >= 3 else img[:, :, 0]
    center = None
    candidates = [d for d in DETECTORS if d[0] == locked_dict] if locked_dict else DETECTORS
    for name, det in candidates:
        corners, ids, _ = det.detectMarkers(gray)
        if ids is not None and len(ids) > 0:
            if locked_dict is None:
                locked_dict = name
                print(f"[bridge] marker detected: {name}, id {int(ids[0][0])}")
            center = corners[0][0].mean(axis=0)
            break
    with lock:
        state["fx"], state["fy"] = K[0], K[4]
        state["seen"] = center is not None
        state["t_img"] = time.time()
        if center is not None:
            state["du"] = float(center[0] - K[2])  # pixels right of image centre
            state["dv"] = float(center[1] - K[5])  # pixels below image centre
    if args.show:
        vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if center is not None:
            cv2.circle(vis, (int(center[0]), int(center[1])), 10, (0, 0, 255), 2)
        show_frame = vis


node = Node()
ok = (node.subscribe(CameraInfo, args.info, on_info)
      and node.subscribe(Image, args.image, on_image)
      and node.subscribe(Pose_V, f"/world/{args.world}/pose/info", on_pose))
if not ok:
    raise SystemExit("Subscribing failed - check the topic names")

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
print("[bridge] running - Ctrl+C to stop")
last_print = 0.0
try:
    while True:
        with lock:
            out = dict(state)
        sock.sendto(json.dumps(out).encode(), ("127.0.0.1", 5005))
        if time.time() - last_print > 2:
            last_print = time.time()
            gt = [round(v, 2) for v in out["gt"]] if out["gt"] else None
            print(f"[bridge] camera={'ok' if K else 'waiting'} "
                  f"marker={'seen' if out['seen'] else '-'} drone_xyz={gt}")
        if args.show and show_frame is not None:
            cv2.imshow("down camera", show_frame)
            cv2.waitKey(1)
        time.sleep(0.03)
except KeyboardInterrupt:
    pass
