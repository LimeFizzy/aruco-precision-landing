#!/usr/bin/env python3
"""Runs the landing trials. Run inside the venv (needs mavsdk < 4):
  python trials.py baseline  --marker X Y      PX4 Land mode, no vision
  python trials.py calibrate --marker X Y      one-time camera axis check
  python trials.py aruco     --marker X Y      ArUco + P controller
  python trials.py aruco     --marker X Y --controller p_tc       ... with tilt compensation
  python trials.py aruco     --marker X Y --controller pi --ki K  ... PI controller
"""
import argparse
import asyncio
import csv
import json
import math
import os
import random
import signal
import sys
import time
import traceback

from mavsdk import System
from mavsdk.offboard import PositionNedYaw, VelocityBodyYawspeed
from mavsdk.telemetry import LandedState

ap = argparse.ArgumentParser()
ap.add_argument("method", choices=["baseline", "aruco", "calibrate"])
ap.add_argument("--marker", type=float, nargs=2, required=True, metavar=("X", "Y"),
                help="marker x y in Gazebo world coordinates (m)")
ap.add_argument("--n", type=int, default=20, help="number of trials")
ap.add_argument("--sigma", type=float, default=1.5, help="injected GPS error, std per axis (m)")
ap.add_argument("--alt", type=float, default=8.0, help="start altitude (m)")
ap.add_argument("--kp", type=float, default=0.4, help="P gain (1/s)")
ap.add_argument("--vmax", type=float, default=1.0, help="max horizontal speed (m/s)")
ap.add_argument("--seed", type=int, default=42, help="same seed = same GPS errors")
ap.add_argument("--out", default=None, help="CSV file (default results_<method>.csv)")
ap.add_argument("--controller", choices=["p", "pi", "p_tc", "pi_tc"], default="p",
                help="aruco: p = P on the camera-frame offset (Exp 1-3); pi = + integral; "
                     "_tc = offset corrected for roll/pitch (tilt compensation)")
ap.add_argument("--ki", type=float, default=0.0, help="I gain (1/s^2), needed for pi / pi_tc")
ap.add_argument("--hover", type=float, default=0.0,
                help="aruco: first hold altitude for this many seconds under vision control and "
                     "record the true offset from the marker over its second half (steady-state "
                     "bias test), then land normally")
ap.add_argument("--alt-source", choices=["px4", "gt"], default="px4",
                help="altitude used by the ArUco controller: px4 = PX4 relative altitude (Exp 1-3; "
                     "can be ~1 m off in some flights), gt = Gazebo ground truth above the takeoff "
                     "point (an ideal rangefinder, Exp 4)")
args = ap.parse_args()
if args.method == "aruco" and args.controller.startswith("pi") and args.ki <= 0:
    ap.error("--controller pi/pi_tc needs --ki > 0")
if args.hover > 0 and args.method != "aruco":
    ap.error("--hover is only for the aruco method")
MX, MY = args.marker
CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib.json")
HEADER = ["method", "trial", "sigma_m", "gps_err_n_m", "gps_err_e_m",
          "dx_east_m", "dy_north_m", "error_m", "time_s", "fallback",
          "telem_restarts", "controller", "kp", "ki",
          "roll_mean_deg", "pitch_mean_deg", "alt_fallback",
          "hover_s", "hover_dx_east_m", "hover_dy_north_m", "hover_roll_deg",
          "hover_alt_m", "hover_meas_right_m", "alt_source"]
OUT = args.out or f"results_{args.method}.csv"
if args.method != "calibrate" and os.path.exists(OUT):
    with open(OUT) as _fh:
        if _fh.readline().strip().split(",") != HEADER:
            ap.error(f"{OUT} has a different CSV header - use a new --out file")
SETUP_ATTEMPTS = 3  # fly_to_start attempts per trial (nothing is measured before it succeeds)
STALE_S = {"position": 3.0, "ned": 3.0, "attitude": 3.0, "landed": 5.0, "armed": 5.0}
I_MAX_VEL = 0.3  # max velocity (m/s) the integral term may add (anti-windup)


class Bridge(asyncio.DatagramProtocol):
    """Receives the latest state from vision_bridge.py."""
    def __init__(self):
        self.s = {}

    def datagram_received(self, data, addr):
        self.s = json.loads(data)

    def marker(self):
        """Fresh marker offset in normalised image units (pixels / focal length), or None."""
        s = self.s
        if s.get("seen") and s.get("fx") and time.time() - s.get("t_img", 0) < 0.3:
            return s["du"] / s["fx"], s["dv"] / s["fy"]
        return None


class Tele:
    alt = 0.0
    ned = (0.0, 0.0, 0.0)
    rpy = (0.0, 0.0, 0.0)  # roll, pitch, yaw (deg)
    landed = None
    armed = False
    seen = {}      # stream name -> time of its last message
    restarts = 0   # streams resubscribed so far
    alt_fallback = False  # last takeoff check passed on Gazebo altitude only
    gz0 = 0.0             # Gazebo z of the drone on the ground before this takeoff


async def follow_telemetry(drone, t):
    """Keeps the telemetry streams alive. A MAVSDK stream can go silent after ~10 min
    (Exp 3: takeoffs timed out while PX4 hovered at 8 m), so a stream that ends or sends
    nothing for STALE_S seconds is resubscribed."""
    async def pos():
        async for p in drone.telemetry.position():
            t.alt = p.relative_altitude_m
            t.seen["position"] = time.time()

    async def ned():
        async for pv in drone.telemetry.position_velocity_ned():
            t.ned = (pv.position.north_m, pv.position.east_m, pv.position.down_m)
            t.seen["ned"] = time.time()

    async def att():
        async for a in drone.telemetry.attitude_euler():
            t.rpy = (a.roll_deg, a.pitch_deg, a.yaw_deg)
            t.seen["attitude"] = time.time()

    async def landed():
        async for ls in drone.telemetry.landed_state():
            t.landed = ls
            t.seen["landed"] = time.time()

    async def armed():
        async for a in drone.telemetry.armed():
            t.armed = a
            t.seen["armed"] = time.time()

    streams = {"position": pos, "ned": ned, "attitude": att, "landed": landed, "armed": armed}
    t.seen = {n: time.time() for n in streams}
    tasks = {n: asyncio.ensure_future(f()) for n, f in streams.items()}

    async def watchdog():
        while True:
            await asyncio.sleep(1.0)
            for n, f in streams.items():
                age = time.time() - t.seen[n]
                if tasks[n].done() or age > STALE_S[n]:
                    why = "ended" if tasks[n].done() else f"silent for {age:.0f} s"
                    print(f"  [telemetry] '{n}' {why} - resubscribing")
                    tasks[n].cancel()
                    t.seen[n] = time.time()
                    t.restarts += 1
                    tasks[n] = asyncio.ensure_future(f())

    asyncio.ensure_future(watchdog())


async def wait_until(cond, timeout=120.0, dt=0.1):
    t0 = time.time()
    while not cond():
        if time.time() - t0 > timeout:
            raise TimeoutError("timed out waiting for the drone")
        await asyncio.sleep(dt)


def clamp(v, m):
    return max(-m, min(m, v))


async def fly_to_start(drone, t, br, err_n, err_e):
    """Take off and hover at alt above the marker's position + injected GPS error."""
    await wait_until(lambda: not t.armed, 60)
    await asyncio.sleep(2)
    gx, gy, gz0 = br.s["gt"]
    t.gz0 = gz0
    # Gazebo world: x = east, y = north. PX4 local frame: north, east, down.
    tn = t.ned[0] + (MY - gy) + err_n
    te = t.ned[1] + (MX - gx) + err_e
    await drone.action.set_takeoff_altitude(args.alt)
    try:
        await drone.action.hold()  # leave Land mode after the previous trial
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
    # PX4 altitude, or Gazebo ground truth if the telemetry lags
    await wait_until(lambda: max(t.alt, br.s["gt"][2] - gz0) > args.alt - 0.7, 60)
    t.alt_fallback = t.alt <= args.alt - 0.7
    if t.alt_fallback:
        print(f"  [takeoff] PX4 altitude {t.alt:.2f} m lagging - Gazebo altitude "
              f"{br.s['gt'][2] - gz0:.2f} m used for the takeoff check")
    await drone.offboard.set_position_ned(PositionNedYaw(t.ned[0], t.ned[1], t.ned[2], 0.0))
    await drone.offboard.start()
    await drone.offboard.set_position_ned(PositionNedYaw(tn, te, -args.alt, 0.0))
    await wait_until(lambda: math.hypot(t.ned[0] - tn, t.ned[1] - te) < 0.15
                     and abs(t.ned[2] + args.alt) < 0.3, 90)
    await asyncio.sleep(3)  # let it settle


async def abort_setup(drone, t):
    """Lands after a failed fly_to_start so the trial can be repeated (nothing measured yet)."""
    for cmd in (drone.offboard.stop, drone.action.land):
        try:
            await cmd()
        except Exception:
            pass
    await wait_until(lambda: not t.armed, 180)


async def finish(t, br):
    """Wait for touchdown, read the true landing position, wait for auto-disarm."""
    await wait_until(lambda: t.landed == LandedState.ON_GROUND, 180)
    t_land = time.time()
    await asyncio.sleep(2)
    gx, gy, _ = br.s["gt"]
    await wait_until(lambda: not t.armed, 30)
    return t_land, gx, gy


async def land_baseline(drone):
    await drone.action.land()  # PX4 Land mode: descends straight down using GPS position
    return False


def marker_offset(m, calib, alt, roll_deg, pitch_deg, compensate):
    """Marker offset (forward, right) in metres. The camera is fixed to the body, so
    without compensation the offset is in the tilted body frame (Exp 1-3). With
    compensation the camera ray (fwd, right, 1) is rotated into the level, heading-aligned
    frame, R = Ry(pitch) * Rx(roll), the frame PX4 uses for velocity_body commands."""
    bx, by = calib["bx"], calib["by"]
    fwd = m[0] * bx[0] + m[1] * bx[1]    # ray forward / down, body frame
    right = m[0] * by[0] + m[1] * by[1]  # ray right / down, body frame
    if not compensate:
        return fwd * alt, right * alt
    r, p = math.radians(roll_deg), math.radians(pitch_deg)
    y1 = math.cos(r) * right - math.sin(r)   # Rx(roll)
    z1 = math.sin(r) * right + math.cos(r)
    x2 = math.cos(p) * fwd + math.sin(p) * z1  # Ry(pitch)
    z2 = -math.sin(p) * fwd + math.cos(p) * z1
    return x2 / z2 * alt, y1 / z2 * alt


async def land_aruco(drone, t, br, calib, stats):
    """P or PI controller on the marker offset, descending only while centred."""
    compensate = args.controller.endswith("_tc")
    use_i = args.controller.startswith("pi")
    i_max = I_MAX_VEL / args.ki if use_i else 0.0
    ix = iy = 0.0
    t_prev = time.time()
    last_seen = time.time()
    hover_end = time.time() + args.hover  # in the past when --hover is 0
    while True:
        m = br.marker()
        h = br.s["gt"][2] - t.gz0 if args.alt_source == "gt" else t.alt
        alt = max(h, 0.2)
        now = time.time()
        dt, t_prev = min(now - t_prev, 0.2), now
        roll, pitch, _ = t.rpy
        stats["roll"].append(roll)
        stats["pitch"].append(pitch)
        hovering = now < hover_end
        if m is not None:
            last_seen = now
            ex, ey = marker_offset(m, calib, alt, roll, pitch, compensate)  # forward, right (m)
            err = math.hypot(ex, ey)
            if alt < 0.8 and not hovering:
                break  # close enough: final touchdown
            if use_i:
                ix = clamp(ix + ex * dt, i_max)
                iy = clamp(iy + ey * dt, i_max)
            vx = clamp(args.kp * ex + args.ki * ix, args.vmax)
            vy = clamp(args.kp * ey + args.ki * iy, args.vmax)
            vz = (0.6 if alt > 2.0 else 0.3) if err < max(0.15, 0.08 * alt) else 0.0
            if hovering:
                vz = 0.0
                if now > hover_end - args.hover / 2:  # settled half: record the steady state
                    gx, gy, _ = br.s["gt"]
                    stats["hover_dx"].append(gx - MX)
                    stats["hover_dy"].append(gy - MY)
                    stats["hover_roll"].append(roll)
                    stats["hover_alt"].append(alt)
                    stats["hover_meas_right"].append(ey)
        else:
            if alt < 1.0:
                break  # marker fills the view near the ground: touch down
            if time.time() - last_seen > 5.0:
                await drone.action.land()
                return True  # fallback: marker lost, normal PX4 landing
            vx = vy = 0.0
            vz = -0.3 if alt < args.alt + 2 else 0.0  # climb to find the marker
        await drone.offboard.set_velocity_body(VelocityBodyYawspeed(vx, vy, vz, 0.0))
        await asyncio.sleep(0.05)
    await drone.action.land()
    return False


async def calibrate(drone, t, br):
    """Moves forward and right by 1 m and sees how the marker moves in the image."""
    await fly_to_start(drone, t, br, 0.0, 0.0)
    await wait_until(lambda: br.marker() is not None, 15)

    async def avg():
        xs, ys = [], []
        while len(xs) < 20:
            m = br.marker()
            if m:
                xs.append(m[0])
                ys.append(m[1])
            await asyncio.sleep(0.05)
        return sum(xs) / len(xs), sum(ys) / len(ys)

    async def nudge(vx, vy):
        for _ in range(40):  # 2 s at 0.5 m/s = 1 m
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(vx, vy, 0.0, 0.0))
            await asyncio.sleep(0.05)
        for _ in range(60):  # 3 s stop
            await drone.offboard.set_velocity_body(VelocityBodyYawspeed(0.0, 0.0, 0.0, 0.0))
            await asyncio.sleep(0.05)

    def image_dir(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        n = math.hypot(dx, dy)
        return [-dx / n, -dy / n]  # marker moves opposite to the drone

    m0 = await avg(); await nudge(0.5, 0.0); m1 = await avg(); await nudge(-0.5, 0.0)
    m2 = await avg(); await nudge(0.0, 0.5); m3 = await avg(); await nudge(0.0, -0.5)
    bx, by = image_dir(m0, m1), image_dir(m2, m3)
    with open(CALIB_FILE, "w") as f:
        json.dump({"bx": bx, "by": by}, f)
    dot = bx[0] * by[0] + bx[1] * by[1]
    print(f"Forward = image {bx}, right = image {by}, dot = {dot:.2f} (should be near 0)")
    print(f"Saved {CALIB_FILE}")
    await drone.action.land()
    await finish(t, br)


async def main():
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

    if args.method == "calibrate":
        await calibrate(drone, t, br)
        return
    calib = None
    if args.method == "aruco":
        if not os.path.exists(CALIB_FILE):
            raise SystemExit("Run 'python trials.py calibrate ...' first")
        with open(CALIB_FILE) as f:
            calib = json.load(f)

    rng = random.Random(args.seed)
    new_file = not os.path.exists(OUT)
    with open(OUT, "a", newline="") as f:
        w = csv.writer(f)
        if new_file:
            w.writerow(HEADER)
        controller = "px4" if args.method == "baseline" else args.controller
        for i in range(1, args.n + 1):
            en, ee = rng.gauss(0, args.sigma), rng.gauss(0, args.sigma)
            print(f"\nTrial {i}/{args.n}: injected GPS error N={en:+.2f} m, E={ee:+.2f} m")
            restarts0 = t.restarts
            for attempt in range(1, SETUP_ATTEMPTS + 1):
                try:
                    await fly_to_start(drone, t, br, en, ee)
                    break
                except TimeoutError as e:
                    if attempt == SETUP_ATTEMPTS:
                        raise
                    print(f"  setup failed ({e}) - landing, then repeating trial {i} "
                          f"with the same GPS error (attempt {attempt + 1}/{SETUP_ATTEMPTS})")
                    await abort_setup(drone, t)
            t0 = time.time()
            stats = {"roll": [], "pitch": [], "hover_dx": [], "hover_dy": [], "hover_roll": [],
                     "hover_alt": [], "hover_meas_right": []}  # attitude / hover during the descent
            if args.method == "baseline":
                fallback = await land_baseline(drone)
            else:
                fallback = await land_aruco(drone, t, br, calib, stats)
            t_land, lx, ly = await finish(t, br)
            dx, dy = lx - MX, ly - MY
            err = math.hypot(dx, dy)
            note = "  (fallback: marker lost)" if fallback else ""
            restarts = t.restarts - restarts0
            if restarts:
                note += f"  (telemetry resubscribed {restarts}x)"
            mean = lambda v, nd=2: round(sum(v) / len(v), nd) if v else ""
            if args.hover > 0:
                print(f"  hover {args.hover:.0f} s: true offset east {mean(stats['hover_dx'], 3)} m, "
                      f"north {mean(stats['hover_dy'], 3)} m, controller's measured offset right "
                      f"{mean(stats['hover_meas_right'], 3)} m, roll {mean(stats['hover_roll'])} deg")
            print(f"  landed {err:.2f} m from the marker in {t_land - t0:.1f} s{note}")
            w.writerow([args.method, i, args.sigma, round(en, 3), round(ee, 3),
                        round(dx, 3), round(dy, 3), round(err, 3),
                        round(t_land - t0, 2), int(fallback), restarts,
                        controller, args.kp if controller != "px4" else "",
                        args.ki if controller.startswith("pi") else "",
                        mean(stats["roll"]), mean(stats["pitch"]), int(t.alt_fallback),
                        args.hover if args.hover > 0 else "", mean(stats["hover_dx"], 3),
                        mean(stats["hover_dy"], 3), mean(stats["hover_roll"]),
                        mean(stats["hover_alt"]), mean(stats["hover_meas_right"], 3),
                        args.alt_source if controller != "px4" else ""])
            f.flush()
    print(f"\nDone. Results saved to {OUT}")


def hard_exit(code):
    """MAVSDK often hangs at interpreter shutdown: stop our mavsdk_server, exit at once."""
    sys.stdout.flush()
    sys.stderr.flush()
    me = str(os.getpid())
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                with open(f"/proc/{d}/stat") as fh:
                    if fh.read().rsplit(")", 1)[1].split()[1] == me:  # field 4 = parent pid
                        os.kill(int(d), signal.SIGTERM)
            except (OSError, IndexError):
                pass
    os._exit(code)


if __name__ == "__main__":
    code = 0
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        code = 130
    except SystemExit as e:
        if e.code not in (None, 0):
            print(e.code, file=sys.stderr)
            code = 1
    except Exception:
        traceback.print_exc()
        code = 1
    hard_exit(code)
