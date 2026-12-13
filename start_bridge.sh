#!/usr/bin/env bash
# Terminal 2: ArUco vision bridge (system python3, not the venv).
# Start after Terminal 1 shows "pxh>". Leave it running; expect "camera=ok marker=seen".
CAM=/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera
pkill -f vision_bridge.py 2>/dev/null
echo "Waiting for the camera topic (start Terminal 1 first)..."
for _ in $(seq 60); do
  gz topic -l 2>/dev/null | grep -q "$CAM/image" && break
  sleep 2
done
cd "$(dirname "$0")" || exit 1
exec /usr/bin/python3 vision_bridge.py --image "$CAM/image" --info "$CAM/camera_info" --show
