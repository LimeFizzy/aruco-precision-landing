#!/usr/bin/env python3
"""Checks that wind.py really pushes the drone. Run in the venv with the simulation
and vision_bridge.py running (and no trials.py):
  python wind_check.py --speed 5 --from 270

Hovers --alt m above the marker with PX4 position hold: --hold s without wind, then
wind on (--settle s transient, --hold s steady), then lands. Reports tilt, drift and
the camera's apparent marker offset (the tilt bias) for both phases, and saves every
sample to --out.
"""
import argparse
import asyncio
import csv
import json
import math
import os
import subprocess
import time

from mavsdk import System
from mavsdk.offboard import PositionNedYaw
from mavsdk.telemetry import LandedState

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("--marker", type=float, nargs=2, default=[0.0, 0.0], metavar=("X", "Y"))
ap.add_argument("--alt", type=float, default=8.0, help="hover altitude (m)")
ap.add_argument("--min-tilt", type=float, default=1.0,
                help="tilt increase (deg) needed to call the wind effective")
ap.add_argument("--speed", type=float, default=5.0, help="wind speed (m/s), passed to wind.py")
ap.add_argument("--from", dest="from_deg", type=float, default=270.0, help="passed to wind.py")
ap.add_argument("--hold", type=float, default=20.0, help="seconds recorded per phase")
ap.add_argument("--settle", type=float, default=8.0, help="seconds after wind on, not in the steady stats")
ap.add_argument("--out", default="wind_check.csv")
args = ap.parse_args()
MX, MY = args.marker


def wind(*extra):
    cmd = ["/usr/bin/python3", os.path.join(HERE, "wind.py"), *extra]
    print("  $", " ".join(cmd[1:]))
    subprocess.run(cmd, check=True)


class Bridge(asyncio.DatagramProtocol):
    def __init__(self):
        self.s = {}

    def datagram_received(self, data, addr):
        self.s = json.loads(data)

    def marker(self):
        s = self.s
        if s.get("seen") and s.get("fx") and time.time() - s.get("t_img", 0) < 0.3:
            return s["du"] / s["fx"], s["dv"] / s["fy"]
        return None


class Tele:
    alt = 0.0
    ned = (0.0, 0.0, 0.0)
    rpy = (0.0, 0.0, 0.0)
    landed = None
    armed = False


async def follow_telemetry(drone, t):
    async def pos():
        async for p in drone.telemetry.position():
            t.alt = p.relative_altitude_m

    async def ned():
        async for pv in drone.telemetry.position_velocity_ned():
            t.ned = (pv.position.north_m, pv.position.east_m, pv.position.down_m)

    async def att():
        async for a in drone.telemetry.attitude_euler():
            t.rpy = (a.roll_deg, a.pitch_deg, a.yaw_deg)

    async def landed():
        async for ls in drone.telemetry.landed_state():
            t.landed = ls

    async def armed():
        async for a in drone.telemetry.armed():
            t.armed = a

    for f in (pos, ned, att, landed, armed):
        asyncio.ensure_future(f())


async def wait_until(cond, timeout=120.0, dt=0.1):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > timeout:
            raise TimeoutError("timed out waiting for the drone")
        await asyncio.sleep(dt)


async def fly_to_start(drone, t, br):
    """Same as trials.py with zero GPS error: hover alt above the marker."""
    await wait_until(lambda: not t.armed, 60)
    await asyncio.sleep(2)
    gx, gy, _ = br.s["gt"]
    tn = t.ned[0] + (MY - gy)
    te = t.ned[1] + (MX - gx)
    await drone.action.set_takeoff_altitude(args.alt)
    try:
        await drone.action.hold()
    except Exception:
        pass
    await asyncio.sleep(1)
    for _ in range(10):
        try:
            await drone.action.arm()
            break
        except Exception as e:
            print(f"  arming retry ({e})")
            await asyncio.sleep(2)
    await drone.action.takeoff()
    await wait_until(lambda: t.alt > args.alt - 0.7, 60)
    await drone.offboard.set_position_ned(PositionNedYaw(t.ned[0], t.ned[1], t.ned[2], 0.0))
    await drone.offboard.start()
    await drone.offboard.set_position_ned(PositionNedYaw(tn, te, -args.alt, 0.0))
    await wait_until(lambda: math.hypot(t.ned[0] - tn, t.ned[1] - te) < 0.15
                     and abs(t.ned[2] + args.alt) < 0.3, 90)
    await asyncio.sleep(3)


async def record(t, br, calib, phase, secs, rows):
    t0 = time.time()
    while time.time() - t0 < secs:
        gx, gy, _ = br.s["gt"]
        roll, pitch, yaw = t.rpy
        row = {"t": round(time.time(), 2), "phase": phase, "roll_deg": round(roll, 2),
               "pitch_deg": round(pitch, 2), "yaw_deg": round(yaw, 1),
               "tilt_deg": round(math.degrees(math.acos(
                   max(-1.0, min(1.0, math.cos(math.radians(roll)) * math.cos(math.radians(pitch)))))), 2),
               "gt_x": round(gx, 3), "gt_y": round(gy, 3), "alt": round(t.alt, 2),
               # true marker offset; yaw is held at 0, so forward = north, right = east
               "true_fwd": round(MY - gy, 3), "true_right": round(MX - gx, 3),
               "cam_fwd": "", "cam_right": ""}
        m = br.marker()
        if m is not None and calib:
            bx, by = calib["bx"], calib["by"]
            alt = max(t.alt, 0.2)
            row["cam_fwd"] = round((m[0] * bx[0] + m[1] * bx[1]) * alt, 3)
            row["cam_right"] = round((m[0] * by[0] + m[1] * by[1]) * alt, 3)
        rows.append(row)
        await asyncio.sleep(0.1)


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def stats(rows, phase, ref):
    r = [x for x in rows if x["phase"] == phase]
    cam = [x for x in r if x["cam_fwd"] != ""]
    drift = [math.hypot(x["gt_x"] - ref[0], x["gt_y"] - ref[1]) for x in r]
    bf = mean([x["cam_fwd"] - x["true_fwd"] for x in cam])
    br_ = mean([x["cam_right"] - x["true_right"] for x in cam])
    return {"samples": len(r), "tilt": mean([x["tilt_deg"] for x in r]),
            "roll": mean([x["roll_deg"] for x in r]), "pitch": mean([x["pitch_deg"] for x in r]),
            "drift_mean": mean(drift), "drift_max": max(drift) if drift else float("nan"),
            "bias_fwd": bf, "bias_right": br_, "bias": math.hypot(bf, br_),
            "marker_seen_pct": 100 * len(cam) / len(r) if r else 0}


async def main():
    calib = None
    calib_file = os.path.join(HERE, "calib.json")
    if os.path.exists(calib_file):
        with open(calib_file) as f:
            calib = json.load(f)
    else:
        print("calib.json missing: camera bias will not be measured")

    br = Bridge()
    await asyncio.get_running_loop().create_datagram_endpoint(
        lambda: br, local_addr=("127.0.0.1", 5005))
    drone = System()
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("Waiting for PX4...")
    async for st in drone.core.connection_state():
        if st.is_connected:
            break
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    t = Tele()
    await follow_telemetry(drone, t)
    print("Waiting for vision_bridge.py...")
    await wait_until(lambda: br.s.get("gt") is not None, 30)
    await asyncio.sleep(1)

    wind("clear")
    rows = []
    try:
        print(f"Taking off to {args.alt} m above the marker...")
        await fly_to_start(drone, t, br)
        print(f"Phase 1: no wind, {args.hold:.0f} s")
        await record(t, br, calib, "no_wind", args.hold, rows)
        ref = (mean([x["gt_x"] for x in rows]), mean([x["gt_y"] for x in rows]))
        print("Wind on")
        wind("set", "--speed", str(args.speed), "--from", str(args.from_deg))
        await record(t, br, calib, "transient", args.settle, rows)
        print(f"Phase 2: wind, {args.hold:.0f} s")
        await record(t, br, calib, "wind", args.hold, rows)
    finally:
        wind("clear")
        print("Landing...")
        await drone.action.land()
        await wait_until(lambda: t.landed == LandedState.ON_GROUND, 180)
        await wait_until(lambda: not t.armed, 30)

    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    a, b = stats(rows, "no_wind", ref), stats(rows, "wind", ref)
    c = stats(rows, "transient", ref)
    dt = b["tilt"] - a["tilt"]
    print(f"\nGazebo wind {args.speed} m/s from {args.from_deg:.0f} deg (rotor drag in the motor model)")
    print(f"tilt-bias prediction alt*tan(tilt change): {args.alt * math.tan(math.radians(max(dt, 0))):.2f} m at {args.alt} m")
    print(f"{'':26}{'no wind':>10}{'wind':>10}")
    for k, lab in [("tilt", "mean tilt (deg)"), ("roll", "mean roll (deg)"),
                   ("pitch", "mean pitch (deg)"), ("drift_mean", "mean drift (m)"),
                   ("drift_max", "max drift (m)"), ("bias", "camera bias |.| (m)"),
                   ("bias_fwd", "camera bias fwd (m)"), ("bias_right", "camera bias right (m)"),
                   ("marker_seen_pct", "marker seen (%)")]:
        print(f"{lab:26}{a[k]:10.3f}{b[k]:10.3f}")
    print(f"max drift during the {args.settle:.0f} s transient after wind on: {c['drift_max']:.3f} m")
    ok = dt >= args.min_tilt
    print("\nVERDICT: " + ("wind ACTS on the drone" if ok else "wind does NOT act as expected")
          + f" (tilt change {dt:.2f} deg, needed {args.min_tilt:.2f} deg)")
    print(f"Samples saved to {args.out}")


if __name__ == "__main__":
    asyncio.run(main())
