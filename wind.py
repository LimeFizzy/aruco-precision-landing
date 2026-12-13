#!/usr/bin/env python3
"""Steady wind for the landing experiments. Run with the SYSTEM python3 (needs gz bindings).

Sends the wind velocity to Gazebo's WindEffects system (/world/<world>/wind). The x500's
motor model (gz-sim-multicopter-motor-model-system) uses it for rotor drag from the airspeed
relative to the wind, so no drag constant has to be assumed. Both systems are loaded by
PX4's server.config.

  python3 wind.py set --speed 5 --from 270    # 5 m/s from the west (blows east)
  python3 wind.py clear

The wind stays on until 'clear' or a simulation restart. The applied setting is written to
wind_state.json (copied into each experiment's run_info.txt).
"""
import argparse
import json
import math
import os
import time

from gz.msgs10.wind_pb2 import Wind
from gz.transport13 import Node

STATE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wind_state.json")

ap = argparse.ArgumentParser()
ap.add_argument("action", choices=["set", "clear"])
ap.add_argument("--speed", type=float, default=5.0, help="wind speed (m/s)")
ap.add_argument("--from", dest="from_deg", type=float, default=270.0,
                help="direction the wind comes FROM, degrees clockwise from north (270 = west)")
ap.add_argument("--world", default="aruco")
args = ap.parse_args()


def publish_wind(vx, vy):
    """Publishes one Wind message once the simulator has subscribed."""
    topic = f"/world/{args.world}/wind"
    pub = node.advertise(topic, Wind)
    t0 = time.time()
    while not pub.has_connections():
        if time.time() - t0 > 5.0:
            raise SystemExit(f"Nobody listens on {topic} - is the simulation running "
                             f"with world '{args.world}'?")
        time.sleep(0.1)
    time.sleep(0.3)
    w = Wind()
    w.linear_velocity.x = vx  # Gazebo world: x = east, y = north
    w.linear_velocity.y = vy
    w.enable_wind = True
    pub.publish(w)
    time.sleep(0.3)


node = Node()
if args.action == "clear":
    publish_wind(0.0, 0.0)
    if os.path.exists(STATE_FILE):
        os.remove(STATE_FILE)
    print("wind cleared (0 m/s)")
    raise SystemExit

to = math.radians(args.from_deg + 180.0)
vx, vy = args.speed * math.sin(to), args.speed * math.cos(to)
publish_wind(vx, vy)
state = {"mode": "native", "from_deg": args.from_deg, "world": args.world,
         "set_at": time.strftime("%Y-%m-%d %H:%M:%S"), "speed_m_s": args.speed,
         "wind_east_m_s": round(vx, 3), "wind_north_m_s": round(vy, 3)}
with open(STATE_FILE, "w") as fh:
    json.dump(state, fh, indent=1)
print(f"wind set: {args.speed} m/s from {args.from_deg:.0f} deg "
      f"(east {vx:+.2f} m/s, north {vy:+.2f} m/s)")
