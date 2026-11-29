# =====================================================================
#  main.py  -  RUN THIS to start the whole robot.
#
#  Modes:
#    manual   - keyboard W A S D on the web page (or the phone app)
#    auto     - drives by itself and avoids obstacles (LiDAR + camera)
#    a2b      - A to B: drives forward to the object in front and stops
#    delivery - drives to the object in front, waits for a hand swipe /
#               "Received" button, turns round and comes back.
#               Or: tap point B on the MAP on the web page, press
#               "Start delivery to B" - it turns, drives there, waits,
#               and comes back to A (see route.py, calibrate.py)
#    stop     - motors off
#
#  Extras: sound check (clap or alarm -> pause + photo + log),
#          battery study (run timer + log).
#  All log files go to the  logs/  folder.
#
#  Open the page:  http://<pi-ip>:5000        Video: http://<pi-ip>:5000/video
#
#  Wheel directions are NOT set here. They are set in config.py
#  (LEFT_FWD_PIN, LEFT_BACK_PIN, RIGHT_FWD_PIN, RIGHT_BACK_PIN) - run motor_test.py to find them.
# =====================================================================
import os
import json
import math

import numpy as np
import socket
import threading
import time

from flask import Flask, Response, jsonify, request, send_from_directory

import config
import gpio
from battery_study import BatteryStudy
from delivery import Delivery
from motors import Motors
from navigation import AToB, Navigator
from marker_nav import MarkerTrip
from mapper import GridMap, HomeMatcher, PathService, abs_pose, path_length, plan, plan_via, rel_pose
from route import half_len, nose_gap, nose_hit, pivot_offset, points, side_gaps, tail_gap
from sound_check import SoundCheck

INF_GAP = 1e9
HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(HERE, "logs")
ROUTE_FILE = os.path.join(HERE, "saved_route.json")   # the route you taught (A -> B)
MAP_FILE = os.path.join(HERE, "saved_map.npy")        # the map made while you taught it
os.makedirs(LOG_DIR, exist_ok=True)

MODES = ("manual", "auto", "a2b", "delivery", "camera", "stop")
PROBLEMS = {}   # part name -> why it did not start (shown on the web page)


def try_start(name, make):
    """Start a sensor. If it is missing, print a warning and carry on."""
    try:
        obj = make()
        obj.start()
        print("[ok]   %s" % name)
        return obj
    except Exception as e:
        print("[skip] %s: %s" % (name, e))
        PROBLEMS[name] = str(e)
        return None


def simplify(pts, tol):
    """keep only the corners of a driven path (Douglas-Peucker), tol in cm"""
    if len(pts) < 3:
        return list(pts)
    (x0, y0), (x1, y1) = pts[0], pts[-1]
    dx, dy = x1 - x0, y1 - y0
    L = math.hypot(dx, dy) or 1e-9
    worst, wi = 0.0, 0
    for i in range(1, len(pts) - 1):
        d = abs(dy * (pts[i][0] - x0) - dx * (pts[i][1] - y0)) / L
        if d > worst:
            worst, wi = d, i
    if worst <= tol:
        return [pts[0], pts[-1]]
    return simplify(pts[:wi + 1], tol)[:-1] + simplify(pts[wi:], tol)


class Robot:
    def __init__(self):
        self.motors = Motors()
        self.nav = Navigator()
        self.a2b = AToB()
        self.lock = threading.Lock()
        self.mode = "stop"
        self.reason = "starting"
        self.manual = (0, 0)
        self.manual_time = 0.0
        self.last_event = ""
        self.odo = [0.0, 0.0, 0.0]      # where the car thinks it is: x (cm right of A), y (cm in front of A), heading (deg, + = right)
        self.odo_time = time.time()
        self.odo_lock = threading.Lock()
        self.manual_safety = True       # the page's "Safety stop" tick box
        self.lost = False
        self.lost_since = 0.0
        self.map_quality = -1.0
        self.home_match = None          # what the LiDAR saw at the start point (for coming back exactly)
        self.last_gesture = ("", 0.0)
        self.zero = (0.0, 0.0, 0.0)      # the zero marker on the map
        self.trip = MarkerTrip()          # camera + LiDAR delivery (coloured paper at A and B)
        self.teach = None                 # while you teach a route: list of (x, y) the car drove through
        self.saved = self._load_route()   # the taught route: {"via": [...], "b": [x, y]}
        self.block_dot = None
        self.gmap = GridMap()           # the real map, built from the LiDAR
        self.plans = PathService(self.gmap)
        self.sound = SoundCheck(self, LOG_DIR)
        self.delivery = Delivery(LOG_DIR)

        self.lidar = None
        try:
            from lidar import Lidar
            self.lidar = try_start("RPLIDAR A1", Lidar)
        except ImportError as e:
            print("[skip] RPLIDAR A1: %s" % e)

        self.gesture = None
        try:
            from gesture import GestureSensor
            self.gesture = try_start("gesture sensor",
                                     lambda: GestureSensor(on_gesture=self.on_gesture))
        except ImportError as e:
            print("[skip] gesture sensor: %s" % e)

        self.mic = None
        try:
            from microphone import Microphone
            self.mic = try_start("microphone", lambda: Microphone(
                on_clap=self.sound.heard,
                motion=lambda: (self.motors.left, self.motors.right)))
        except ImportError as e:
            print("[skip] microphone: %s" % e)

        self.cam = None
        if config.CAMERA_ENABLED:
            try:
                from camera import Camera
                self.cam = try_start("AI camera", Camera)
            except ImportError as e:
                print("[skip] AI camera: %s" % e)

        self.study = BatteryStudy(self, LOG_DIR)
        self.study.start()

        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        threading.Thread(target=self.map_loop, daemon=True).start()

    # ---------- events from sensors / app ----------
    def set_mode(self, m, source="app"):
        if m not in MODES:
            return False
        if m == "delivery":
            return self.start_delivery()
        if self.trip.active() and m != "camera":
            self.trip.cancel("camera trip stopped (mode %s)" % m)
        if m == "camera":
            if self.delivery.active():
                self.delivery.cancel("camera trip started")
            self.trip.start()
        if self.delivery.active():
            self.delivery.cancel("mode changed to %s by %s" % (m, source))
        with self.lock:
            self.mode = m
            self.manual = (0, 0)
            self.nav.reset()
            if m == "a2b":
                self.a2b.start(self.distances())
            self.last_event = "%s -> %s" % (source, m)
        print("[mode] %s (from %s)" % (m, source))
        return True

    def start_delivery(self, target=None, via=None, fixed=None):
        """target = (x, y) in cm from point A (x = right, y = forward), or None =
        drive to the object in front."""
        if self.delivery.active():
            return True
        home = self.pose()                  # the REAL start point = where the car is now
        scan = self.scan()
        self.home_match = HomeMatcher(scan) if scan else None
        with self.lock:
            self.delivery.start(self.distances(), target, home, via)
            if fixed:
                self.delivery.fixed = fixed     # your own route: follow it exactly
            self.mode = "delivery"
            self.manual = (0, 0)
            self.last_event = ("delivery started to B = (%.0f, %.0f) cm" % target) if target \
                else "delivery started"
        print("[mode] delivery", target or "")
        return True

    def on_gesture(self, g):
        print("[gesture] %s   (mode=%s, delivery=%s)" % (g, self.mode, self.delivery.phase))
        self.last_gesture = (g, time.time())
        if self.mode == "camera":
            if self.trip.confirm("gesture " + g):
                self.last_event = "DELIVERY DONE (hand on the gesture sensor) - going back to A"
            return
        # during a delivery, any swipe at the destination = "received"
        if self.mode == "delivery":
            if self.delivery.confirm("gesture " + g):
                self.last_event = "DELIVERY DONE (hand on the gesture sensor) - going back to A"
                print("\n==============================================")
                print("   DELIVERY DONE  -  going back to point A")
                print("==============================================\n")
            elif g == "DOWN":
                self.set_mode("stop", "gesture DOWN")
            return
        if g == "NEAR":
            return                     # a hand held close only counts during a delivery
        action = config.GESTURE_ACTIONS.get(g)
        if action:
            self.set_mode(action, "gesture " + g)

    def drive_manual(self, left, right):
        with self.lock:
            if self.mode != "manual":
                if left == 0 and right == 0:
                    return          # "keys released" / window lost focus: do NOT cancel a delivery or auto mode
                if self.trip.active():
                    self.trip.cancel("camera trip cancelled because W A S D was used")
                if self.delivery.active():
                    self.delivery.cancel("manual drive")
                    print("[delivery] cancelled because W A S D was used")
                self.mode = "manual"
                self.nav.reset()
            self.manual = (int(left), int(right))
            self.manual_time = time.time()

    def lidar_ok(self):
        return bool(self.lidar and self.lidar.ok())

    def distances(self):
        """closest thing in front / left / right, in cm from the EDGE of the car (0 = touching).
        The LiDAR's view of the car's own body is ignored."""
        if not self.lidar_ok():
            return {"front": 1200.0, "left": 1200.0, "right": 1200.0}
        if config.NOSE_RELATIVE:
            scan = self.scan()
            if scan:
                pts = points(scan)
                left, right = side_gaps(pts)
                cap = lambda v: 1200.0 if v >= 1000 else v
                return {"front": cap(nose_gap(pts)), "left": cap(left), "right": cap(right)}
        return dict(self.lidar.distances)

    def scan(self):
        """360 LiDAR distances (cm), or None if the LiDAR is not working"""
        return self.lidar.scan_cm() if self.lidar_ok() else None

    def pose(self):
        with self.odo_lock:
            return tuple(self.odo)

    def reset_position(self):
        """the car is standing at A now, facing forward: start a new map"""
        with self.odo_lock:
            self.odo = [0.0, 0.0, 0.0]
        self.gmap.reset()
        self.plans.goal = None
        self.delivery.home = (0.0, 0.0, 0.0)
        self.home_match = None

    # ---------- TEACH A ROUTE: drive A -> B once with W A S D, the car repeats it ----------
    def _load_route(self):
        try:
            with open(ROUTE_FILE) as f:
                r = json.load(f)
            return r if r.get("b") else None
        except (OSError, ValueError):
            return None

    def teach_start(self):
        """the car is at A: start a new map and record where you drive it"""
        if self.delivery.active():
            self.delivery.cancel("teaching a route")
        self.set_mode("manual", "teach")
        self.reset_position()
        self.teach = [(0.0, 0.0)]
        self.last_event = "recording the route - drive to B with W A S D"
        print("[teach] recording started at A - drive to B with W A S D, then press 'Save B here'")

    def _teach_track(self):
        if self.teach is None:
            return
        x, y, h = self.pose()
        lx, ly = self.teach[-1]
        if (x - lx) ** 2 + (y - ly) ** 2 >= 8.0 ** 2:
            self.teach.append((x, y))

    def teach_save_b(self):
        if not self.teach:
            return False, "press '1. Start at A' first"
        x, y, h = self.pose()
        pts = simplify(self.teach + [(x, y)], 6.0)
        if math.hypot(x, y) < 30:
            return False, "B is less than 30 cm from A - drive further first"
        self.saved = {"via": [[round(a, 1), round(b, 1)] for a, b in pts[1:-1]],
                      "b": [round(x, 1), round(y, 1)], "b_heading": round(h, 1)}
        with open(ROUTE_FILE, "w") as f:
            json.dump(self.saved, f)
        try:
            with self.gmap.lock:
                np.save(MAP_FILE, self.gmap.L)     # keep the map that belongs to this route
        except Exception as e:
            print("[teach] could not save the map:", e)
        self.teach = None
        self.last_event = "route saved: A -> B with %d corner(s)" % len(self.saved["via"])
        print("[teach] B saved -", self.last_event)
        return True, ""

    def teach_run(self):
        """the car is back on A, facing the same way as when you started teaching"""
        if not self.saved:
            return False, "no route saved yet - teach one first"
        if self.delivery.active():
            return False, "a delivery is already running"
        self.teach = None
        with self.odo_lock:
            self.odo = [0.0, 0.0, 0.0]        # the car is back on A (same direction as when you taught it)
        self.plans.goal = None
        self.delivery.home = (0.0, 0.0, 0.0)
        try:                                  # use the map made while teaching (same A, same directions)
            L = np.load(MAP_FILE)
            with self.gmap.lock:
                if L.shape == self.gmap.L.shape:
                    self.gmap.L = L.astype(np.float32)
                    self.gmap.updates = max(1, self.gmap.updates)
        except Exception as e:
            print("[teach] no saved map (%s) - using the map as it is" % e)
        via = [tuple(p) for p in self.saved["via"]]
        b = tuple(self.saved["b"])
        self.start_delivery(b, via, via + [b])
        print("[teach] driving the saved route A -> B")
        return True, ""

    def _integrate(self, l, r, dt):
        """update the estimated position from the wheel commands that were really sent"""
        fwd, turn = (l + r) / 2.0, (l - r) / 2.0
        v = config.ROUTE_CM_PER_SEC * fwd / max(1, config.DRIVE_SPEED)
        w = config.ROUTE_DEG_PER_SEC * turn / max(1, config.TURN_SPEED)
        with self.odo_lock:
            self.odo[2] = (self.odo[2] + w * dt + 180.0) % 360.0 - 180.0
            rad = math.radians(self.odo[2])
            self.odo[0] += math.sin(rad) * v * dt
            self.odo[1] += math.cos(rad) * v * dt

    # ---------- the map: 4 times a second ----------
    def map_loop(self):
        while self.running:
            time.sleep(0.25)
            try:
                scan = self.scan()
                if not scan:
                    continue
                if abs(self.motors.left - self.motors.right) / 2.0 > 8:
                    self.turn_t = time.time()
                    continue                      # turning on the spot: the scan is smeared, skip it
                if time.time() - getattr(self, "turn_t", 0.0) < 0.35:
                    continue                      # the LiDAR still has a scan from the turn: skip it
                pose = self.pose()
                # coming back: compare with what the LiDAR saw at the start point
                hm = self.home_match
                if hm and hm.ok() and self.delivery.phase in ("returning", "settling"):
                    rel = rel_pose(self.delivery.home, pose)
                    if (rel[0] ** 2 + rel[1] ** 2) ** 0.5 < 150:
                        better, score = hm.match(scan, rel)
                        if better:
                            new = abs_pose(self.delivery.home, better)
                            with self.odo_lock:
                                self.odo[0] += new[0] - pose[0]
                                self.odo[1] += new[1] - pose[1]
                                self.odo[2] = (self.odo[2] + (new[2] - pose[2]) + 180.0) % 360.0 - 180.0
                            continue
                # line the scan up with the map; only a scan that FITS is added (no smearing)
                wide = time.time() - getattr(self, "turn_t", 0.0) < 3.0 or self.lost
                still = self.motors.left == 0 and self.motors.right == 0
                huge = self.lost and still and time.time() - self.lost_since > 0.8
                new, q = self.gmap.match(pose, scan, wide, huge)
                self.map_quality = q
                if q >= config.MAP_MATCH_OK:
                    with self.odo_lock:
                        self.odo[0] += new[0] - pose[0]
                        self.odo[1] += new[1] - pose[1]
                        self.odo[2] = (self.odo[2] + (new[2] - pose[2]) + 180.0) % 360.0 - 180.0
                    pose = self.pose()
                    if self.lost:
                        print("[map] found my position again (fit %.2f)" % q)
                    self.lost = False
                elif q >= 0:
                    if not self.lost:
                        self.lost_since = time.time()
                    self.lost = True                  # did not fit: do not change the map with it
                    continue
                if self.delivery.active() and q >= 0:
                    continue                          # during a delivery the map is kept as it is (only used to find the car)
                if q < 0 or q >= config.MAP_ADD_OK:
                    self.gmap.update(pose, scan)
                self._teach_track()
            except Exception as e:
                print("[map] error:", e)

    # ---------- main control loop ----------
    def loop(self):
        period = 1.0 / config.LOOP_HZ
        while self.running:
            try:
                self.tick()
            except Exception as e:           # never let one error stop the motors' safety loop
                print("[loop] error:", e)
                self.motors.stop()
                self.reason = "internal error: %s" % e
            time.sleep(period)

    def tick(self):
        with self.lock:
            mode, manual, mt = self.mode, self.manual, self.manual_time
        d = self.distances()
        scan = self.scan()

        if mode == "manual":
            l, r = manual
            if config.MANUAL_TIMEOUT and time.time() - mt > config.MANUAL_TIMEOUT:
                l, r, why = 0, 0, "manual - waiting for a key"
            else:
                why = "manual"
            # safety: do not drive into something (front and back of the CAR, not of the LiDAR)
            self.block_dot = None
            if config.MANUAL_BLOCK_CM and self.manual_safety and self.lidar_ok() and (l + r) != 0:
                fwd = (l + r) > 0
                if config.NOSE_RELATIVE and scan:
                    pts = points(scan)
                    if fwd:
                        gap, dot = nose_hit(pts)
                        self.block_dot = dot if gap < config.MANUAL_BLOCK_CM else None
                    else:
                        gap = tail_gap(pts)
                else:
                    gap = d["front"] if fwd else INF_GAP
                if gap < config.MANUAL_BLOCK_CM:
                    l, r, why = 0, 0, "manual - blocked %s (%.0f cm from the car's edge) - hold SHIFT or untick Safety to override" % (
                        "in front" if fwd else "behind", gap)
        elif mode in ("auto", "a2b", "delivery") and not self.lidar_ok():
            # safety: never drive by itself without the LiDAR
            l, r, why = 0, 0, "LiDAR not working - auto driving paused"
        elif mode == "a2b":
            l, r, why = self.a2b.step(d)
            if self.a2b.done:
                self.last_event = self.a2b.result
                print("[a2b] " + self.a2b.result)
                with self.lock:
                    self.mode = "stop"
        elif mode == "delivery":
            if self.sound.paused() and config.SOUND_PAUSE_DELIVERY:
                l, r, why = 0, 0, "paused"
            else:
                lost_for = time.time() - self.lost_since if self.lost else 0.0
                if self.delivery.route and 0.4 < lost_for < config.LOST_WAIT_SECONDS:
                    # the scan does not fit the map: stand still until the car knows where it is again
                    l, r, why = 0, 0, "Finding my position on the map..."
                else:
                    l, r, why = self.delivery.step(d, scan, self.pose(), self.plans)
            if self.delivery.phase == "done":
                with self.lock:
                    self.mode = "stop"
                self.last_event = "delivery finished: " + self.delivery.last_result
        elif mode == "camera":
            if self.sound.paused() and config.SOUND_PAUSE_DELIVERY:
                l, r, why = 0, 0, "paused"
            else:
                l, r, why = self.trip.step(d, self.cam, scan)
            if self.trip.phase == "done":
                with self.lock:
                    self.mode = "stop"
                self.last_event = "camera trip finished: " + self.trip.result
        elif mode == "auto":
            l, r, why = self.nav.step(d, self.cam)
        else:
            l, r, why = 0, 0, "stopped"

        # ---- sound check: pause after a clap or alarm ----
        # (only the car driving BY ITSELF pauses. Your own W A S D driving never freezes.)
        if self.sound.paused() and mode != "manual" and (mode not in ("delivery", "camera") or config.SOUND_PAUSE_DELIVERY):
            l, r = 0, 0
            left = self.sound.seconds_left()
            why = ("Clap / alarm heard - paused. Press Resume" if left < 0
                   else "Clap / alarm heard - paused, carrying on in %d s" % left)

        self.motors.drive(l, r)
        now = time.time()
        self._integrate(l, r, min(now - self.odo_time, 0.1))
        self.odo_time = now
        self.reason = why

    def status(self):
        return {
            "mode": self.mode,
            "reason": self.reason,
            "left": self.motors.left,
            "right": self.motors.right,
            "lidar": self.lidar_ok(),
            "gesture_seen": self.last_gesture[0] if time.time() - self.last_gesture[1] < 4 else "",
            "lidar_turn": config.LIDAR_ANGLE_OFFSET, "lidar_flip": config.LIDAR_FLIPPED,
            "distances": {k: round(v, 1) for k, v in self.distances().items()},
            "camera": {
                "on": self.cam is not None,
                "error": PROBLEMS.get("AI camera"),
                "blocked": bool(self.cam and self.cam.blocked),
                "objects": [n for n, s, b in self.cam.detections] if self.cam else [],
            },
            "gesture": self.gesture.last if self.gesture else None,
            "mic_level": self.mic.level if self.mic else None,
            "mic_ok": bool(self.mic and self.mic.connected),
            "mic_floor": round(self.mic.floor) if self.mic and self.mic.floor is not None else None,
            "mic_last": self.mic.last_kind if self.mic else None,
            "limits": {"stop": config.STOP_DIST, "slow": config.SLOW_DIST,
                       "side": config.SIDE_DIST},
            "map": {"occupied": self.gmap.occupied_count(), "fit": round(getattr(self, "map_quality", -1), 2)},
            "manual_safety": self.manual_safety,
            "block_dot": ({"f": round(self.block_dot[0] + pivot_offset(), 1), "s": round(self.block_dot[1], 1),
                           "r": round(self.block_dot[2], 1)} if self.block_dot else None),
            "car": {"hl": half_len(), "hw": config.CAR_HALF_WIDTH_CM, "piv": pivot_offset(),
                    "avoid": config.ROUTE_AVOID_CM, "margin": config.ROUTE_SIDE_MARGIN_CM},
            "speed_default": config.DRIVE_SPEED,
            "last_event": self.last_event,
            "problems": PROBLEMS,
            "sound": self.sound.status(),
            "delivery": self.delivery.status(),
            "zero": [round(v, 1) for v in self.zero],
            "teach": {"recording": self.teach is not None,
                      "points": [[round(a, 1), round(b, 1)] for a, b in (self.teach or [])][-400:],
                      "saved": self.saved},
            "trip": self.trip.status(),
            "markers_seen": [c for c in (config.MARKER_B_COLOUR, config.MARKER_A_COLOUR)
                             if self.cam and hasattr(self.cam, "marker") and self.cam.marker(c)],
            "study": self.study.status(),
        }

    def shutdown(self):
        self.running = False
        time.sleep(0.1)
        self.motors.close()
        time.sleep(0.1)
        for part in (self.study, self.lidar, self.gesture, self.mic, self.cam):
            if part:
                try:
                    part.stop()
                except Exception:
                    pass
        gpio.close()


# =====================================================================
#  Web server (Flask) - the page below + simple URLs for a phone app
# =====================================================================
PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>RC Robot Dashboard</title>
<style>
  * { box-sizing: border-box; }
  body { margin: 0; font-family: Arial, sans-serif; background: #14181d; color: #e8e8e8; }
  header { padding: 10px 16px; background: #1f262e; display: flex; justify-content: space-between; align-items: center; }
  header h1 { font-size: 18px; margin: 0; }
  #mode { font-weight: bold; color: #7fd4ff; }
  .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; padding: 12px; }
  @media (max-width: 820px) { .grid { grid-template-columns: 1fr; } }
  .card { background: #1f262e; border-radius: 8px; padding: 12px; }
  .card h2 { font-size: 14px; margin: 0 0 8px 0; color: #9fb3c8; text-transform: uppercase; letter-spacing: 1px; }
  #video { width: 100%; height: 40vh; object-fit: contain; border-radius: 6px; background: #000; display: block; }
  .grid { align-items: start; }
  .col { display: flex; flex-direction: column; gap: 12px; min-width: 0; }
  .col .card { margin: 0; }
  .toast { position: fixed; top: 12px; left: 50%; transform: translateX(-50%); z-index: 99; background: #fff; color: #000;
           font-size: 30px; font-weight: bold; padding: 14px 30px; border: 4px solid #000; border-radius: 10px; }
  canvas { width: 100%; max-width: 420px; display: block; margin: 0 auto; background: #0d1014; border-radius: 6px; }
  .dist { display: flex; gap: 8px; margin-top: 8px; }
  .dist div { flex: 1; text-align: center; background: #0d1014; padding: 8px; border-radius: 6px; }
  .dist b { display: block; font-size: 20px; }
  .keys { display: grid; grid-template-columns: repeat(3, 70px); grid-template-rows: repeat(2, 70px); gap: 8px; justify-content: center; margin: 10px 0; }
  .key { background: #2b3641; border: 2px solid #3d4b59; border-radius: 10px; color: #fff; font-size: 24px; font-weight: bold; cursor: pointer; user-select: none; touch-action: none; }
  .key small { display: block; font-size: 10px; font-weight: normal; color: #9fb3c8; }
  .key.on { background: #2f8f5b; border-color: #5fd093; }
  .w { grid-column: 2; grid-row: 1; } .a { grid-column: 1; grid-row: 2; } .s { grid-column: 2; grid-row: 2; } .d { grid-column: 3; grid-row: 2; }
  .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin: 8px 0; }
  button.m { background: #2b3641; border: 1px solid #3d4b59; color: #fff; padding: 8px 14px; border-radius: 6px; cursor: pointer; }
  button.m.active { background: #1c6fb0; }
  button.stop { background: #b3261e; border: none; color: #fff; padding: 10px 18px; border-radius: 6px; font-weight: bold; cursor: pointer; }
  #reason { background: #0d1014; padding: 8px; border-radius: 6px; font-family: monospace; font-size: 13px; min-height: 36px; }
  .small { font-size: 12px; color: #9fb3c8; }
  input[type=range] { width: 160px; }
  #bmap { cursor: crosshair; touch-action: manipulation; height: 40vh; width: auto; max-width: 100%; background: #9a9a9a; }
  .banner { background: #fff; color: #000; font-weight: bold; font-size: 22px; text-align: center; padding: 8px; border-radius: 6px; margin-bottom: 8px; }
</style>
</head>
<body>
<header>
  <h1>RC Robot Dashboard</h1>
  <div>Mode: <span id="mode">-</span> &nbsp; Motors L <span id="ml">0</span> / R <span id="mr">0</span></div>
</header>

<div id="toast" class="toast" style="display:none"></div>
<div class="grid">
<div class="col">
  <div class="card">
    <h2>Camera</h2>
    <img id="video" alt="camera">
    <div class="small" id="cam">camera: -</div>
  </div>

  <div class="card">
    <h2>Drive (keyboard W A S D)</h2>
    <div class="keys">
      <button class="key w" id="kw">W<small>forward</small></button>
      <button class="key a" id="ka">A<small>left</small></button>
      <button class="key s" id="ks">S<small>back</small></button>
      <button class="key d" id="kd">D<small>right</small></button>
    </div>
    <div class="row">
      Speed <input type="range" id="speed" min="30" max="100" value="60"> <b id="speedv">60</b>
      <button class="stop" id="stopbtn">STOP (space)</button>
    </div>
    <div class="row"><label><input type="checkbox" id="safety" checked> Safety stop (the car will not drive into something the LiDAR sees)</label></div>
    <div class="small">Hold a key to drive. Release to stop. W+A or W+D turns while moving. Space = stop.
      Wheel directions are fixed in config.py (run motor_test.py), not on this page.</div>
  </div>
</div>
<div class="col">
  <div class="card">
    <h2>Navigation map</h2>
    <div id="banner" class="banner" style="display:none"></div>
    <canvas id="bmap" width="560" height="560"></canvas>
    <div class="dist">
      <div>Front<b id="df">-</b>cm</div>
      <div>Left<b id="dl">-</b>cm</div>
      <div>Right<b id="dr">-</b>cm</div>
    </div>
    <div class="small" id="lidarok"></div>
    <div class="small" id="binfo" style="margin-top:6px;display:none">Tap the map to choose point B.</div>
    <div class="row" style="display:none"><label><input type="checkbox" id="ownway"> Choose my own way: tap the corners in order, the LAST tap = B</label></div>
    <div class="row">
      <button class="m" id="godel" style="display:none">Start delivery to B</button>
      <button class="m" id="clearb" style="display:none">Clear B / points</button>
      <button class="m" id="atA" style="display:none">New map here (car = A)</button>
      <button class="m" id="zero">Set zero point here</button>
      <button class="m" id="mapreset">Reset map</button>
      <button class="m" id="body" title="Move everything 40 cm away from the car first">Learn car body</button>
    </div>
    <div class="row" style="border:2px solid #fff;border-radius:6px;padding:6px;margin-top:6px">
      <b>Teach a route:</b>
      <button class="m" id="tStart">1. Start at A (record)</button>
      <button class="m" id="tB">2. Save B here</button>
      <button class="m" id="tRun" style="font-weight:bold">3. Go A &rarr; B (saved route)</button>
      <span class="small" id="tInfo"></span>
      <button class="m" id="camtrip" style="font-weight:bold;display:none">Camera + LiDAR delivery</button>
      <label class="small"><input type="checkbox" id="showdots" checked> show what the LiDAR sees now (small dots)</label>
    </div>
    <div class="small">Black = walls and boxes, white = free floor, grey = not seen yet. Grid lines are 50 cm apart.
      "0" = zero point. Teach a route: put the car on A, press 1, drive to B with W A S D, press 2. Then put the car back on A
      (same direction) and press 3. At B hold your hand over the gesture sensor (or press R on the keyboard):
      "DELIVERY DONE" and the car goes back to A. If it meets an obstacle it backs up and tries another angle.</div>
  </div>

  <div class="card">
    <h2>Mode and status</h2>
    <div class="row" id="modes"></div>
    <div class="row">
      <button class="m" id="recv" style="display:none">Received (delivery)</button>
      <button class="m" id="resume">Resume (after clap / alarm)</button>
      <button class="m" id="snd">Sound check: -</button>
    </div>
    <div id="reason">-</div>
    <div class="small" id="extra" style="margin-top:8px"></div>
  </div>
</div>
</div>

<script>
"use strict";
const $ = id => document.getElementById(id);
const MODES = ["manual", "auto", "a2b", "delivery", "camera", "stop"];

// ---------- settings that are remembered in this browser ----------
function load(k, d) { try { const v = localStorage.getItem(k); return v === null ? d : v; } catch (e) { return d; } }
function save(k, v) { try { localStorage.setItem(k, v); } catch (e) {} }
$("speed").value = load("speed", "60"); $("speedv").textContent = $("speed").value;
$("speed").oninput = e => { $("speedv").textContent = e.target.value; save("speed", e.target.value); };

// ---------- driving with W A S D ----------
const down = { w: false, a: false, s: false, d: false };
const keyBtn = { w: $("kw"), a: $("ka"), s: $("ks"), d: $("kd") };
let lastSent = "";
let timer = null;

function clamp(v) { return Math.max(-100, Math.min(100, Math.round(v))); }

function wheels() {
  const sp = parseInt($("speed").value, 10);
  let f = (down.w ? 1 : 0) - (down.s ? 1 : 0);   // forward / back
  let t = (down.d ? 1 : 0) - (down.a ? 1 : 0);   // right / left
  let l, r;
  if (f === 0) { l = t * sp; r = -t * sp; }               // spin on the spot
  else { l = f * sp + t * sp * 0.5 * Math.abs(f); r = f * sp - t * sp * 0.5 * Math.abs(f); }
  return [clamp(l), clamp(r)];
}

function sendDrive() {
  const [l, r] = wheels();
  const key = l + "," + r;
  fetch("/drive?l=" + l + "&r=" + r).catch(() => {});
  lastSent = key;
}

function refreshKeys() {
  for (const k in down) keyBtn[k].classList.toggle("on", down[k]);
  const any = down.w || down.a || down.s || down.d;
  if (any && !timer) { sendDrive(); timer = setInterval(sendDrive, 100); }
  if (!any && timer) { clearInterval(timer); timer = null; fetch("/drive?l=0&r=0").catch(() => {}); }
}

function releaseKeys() {           // window lost focus: just let go of the keys
  for (const k in down) down[k] = false;
  refreshKeys();
}
function stopAll() {               // STOP button / space bar: stop EVERYTHING (also a delivery)
  releaseKeys();
  fetch("/mode/stop").catch(() => {});
}

let shiftHeld = false;
window.addEventListener("keydown", e => { if (e.key === "Shift" && !shiftHeld) { shiftHeld = true; fetch("/safety?on=0").catch(() => {}); } }, true);
window.addEventListener("keyup", e => { if (e.key === "Shift") { shiftHeld = false; fetch("/safety?on=" + (safetyWanted ? "1" : "0")).catch(() => {}); } }, true);
window.addEventListener("keydown", e => {
  // arrow keys are NOT used any more - block them so they do nothing
  if (e.key.startsWith("Arrow")) { e.stopImmediatePropagation(); e.preventDefault(); return; }
  if (e.target && /INPUT|TEXTAREA/.test(e.target.tagName) && e.target.type !== "range" && e.target.type !== "checkbox") return;
  const k = e.key.toLowerCase();
  if (k === " ") { e.preventDefault(); stopAll(); return; }
  if (k in down) { e.preventDefault(); if (!down[k]) { down[k] = true; refreshKeys(); } }
}, true);

window.addEventListener("keyup", e => {
  const k = e.key.toLowerCase();
  if (k in down) { down[k] = false; refreshKeys(); }
}, true);

window.addEventListener("blur", releaseKeys);

// on-screen buttons (mouse and touch)
for (const k in keyBtn) {
  const b = keyBtn[k];
  const press = ev => { ev.preventDefault(); down[k] = true; refreshKeys(); };
  const release = ev => { ev.preventDefault(); down[k] = false; refreshKeys(); };
  b.addEventListener("mousedown", press); b.addEventListener("touchstart", press, { passive: false });
  b.addEventListener("mouseup", release); b.addEventListener("mouseleave", release); b.addEventListener("touchend", release);
}
$("stopbtn").onclick = stopAll;

// ---------- modes ----------
MODES.forEach(m => {
  const b = document.createElement("button");
  b.className = "m"; b.id = "m_" + m;
  b.textContent = (m === "a2b" ? "A to B" : (m === "delivery" ? "delivery (object ahead)" : (m === "camera" ? "camera + LiDAR delivery" : m)));
  b.onclick = () => fetch("/mode/" + m).catch(() => {});
  if (m === "a2b" || m === "camera") b.style.display = "none";     // not used
  $("modes").appendChild(b);
});

let safetyWanted = true, firstPoll = true;
$("safety").onchange = e => { safetyWanted = e.target.checked; fetch("/safety?on=" + (safetyWanted ? "1" : "0")).catch(() => {}); };
$("body").onclick = async () => {
  showToast("Learning the car body - keep 40 cm clear...");
  const r = await (await fetch("/lidar/learn_body")).json();
  showToast(r.ok ? "Car body learned ✓ (" + r.angles + " angles ignored)" : r.error);
};
$("zero").onclick = async () => { await fetch("/zero").catch(() => {}); showToast("Zero point set ✓"); };
$("mapreset").onclick = async () => {
  if (!confirm("Throw the map away and start a new one here?")) return;
  const r = await (await fetch("/map/reset")).json(); grid = null; preview = null;
  showToast(r.ok ? "Map reset ✓ - car is at zero" : r.error);
};
// backup for the gesture sensor: press R on the keyboard = "Received"
window.addEventListener("keydown", e => {
  if ((e.key === "r" || e.key === "R") && !e.repeat) fetch("/delivery/received").catch(() => {});
});
$("tStart").onclick = () => fetch("/teach/start").catch(() => {});
$("tB").onclick = async () => { const r = await (await fetch("/teach/b")).json(); if (!r.ok) showToast(r.error); else showToast("B saved ✓"); };
$("tRun").onclick = async () => { const r = await (await fetch("/teach/run")).json(); if (!r.ok) showToast(r.error); };
$("camtrip").onclick = () => fetch("/mode/camera").catch(() => {});
$("recv").onclick = () => fetch("/delivery/received").catch(() => {});
$("resume").onclick = () => fetch("/sound/resume").catch(() => {});
let soundOn = true;
$("snd").onclick = () => fetch("/sound/enable?on=" + (soundOn ? "0" : "1")).catch(() => {});

// ---------- delivery map: the REAL map built by the LiDAR; tap point B ----------
const bm = $("bmap"), bx = bm.getContext("2d");
let B = null;                      // {x, y} in cm from A (x = right, y = forward)
let pose = { x: 0, y: 0, h: 0 };   // where the car thinks it is
let car = { hl: 30, hw: 22, piv: 15, avoid: 25, margin: 6 };   // pose = the middle of the car
let lastScan = null;
let home = [0, 0, 0];             // the real start point of the delivery
let lastPhase = "", lastTrip = "";
let teach = null;                  // taught route from the robot
let zeroPt = [0, 0, 0];           // zero marker
function showToast(t) {
  const el = $("toast"); el.textContent = t; el.style.display = "block";
  clearTimeout(showToast.tm); showToast.tm = setTimeout(() => el.style.display = "none", 6000);
}
let blockDot = null;               // the thing that is stopping the car (red dot)
let grid = null;                   // the map: {res, x, y, w, h, canvas}
let via = [];                     // your own corner points before B (when "Choose my own way" is ticked)
try { const sv = JSON.parse(load("viaPts", "[]")); if (Array.isArray(sv)) via = sv; } catch (e) {}
let preview = null;                // planned path to B (before starting)
let runPath = [];                  // path while the car is driving
let running = false;
try { const sb = JSON.parse(load("pointB", "null")); if (sb) B = sb; } catch (e) {}
B = null;                          // tapping B is not used any more
const PAD = 14;
let view = { x0: -150, y0: -100, k: 1 };
const COL = [[150, 150, 150], [255, 255, 255], [0, 0, 0]];   // unknown = grey, free floor = white, wall / box = black

function computeView() {
  let xs = [0, pose.x], ys = [0, pose.y];
  if (grid) { xs.push(grid.x, grid.x + grid.w * grid.res); ys.push(grid.y, grid.y + grid.h * grid.res); }
  if (B) { xs.push(B.x); ys.push(B.y); }
  if (teach && teach.saved) { [teach.saved.b].concat(teach.saved.via).forEach(q => { xs.push(q[0]); ys.push(q[1]); }); }
  const x0 = Math.min(...xs) - 30, x1 = Math.max(...xs) + 30, y0 = Math.min(...ys) - 30, y1 = Math.max(...ys) + 30;
  const w = Math.max(x1 - x0, 250), h = Math.max(y1 - y0, 250);
  const k = Math.min((bm.width - 2 * PAD) / w, (bm.height - 2 * PAD) / h);
  view = { k: k, x0: (x0 + x1) / 2 - bm.width / 2 / k, y0: (y0 + y1) / 2 - bm.height / 2 / k };
}
function toPx(x, y) { return [(x - view.x0) * view.k, bm.height - (y - view.y0) * view.k]; }
function fromPx(px, py) { return [px / view.k + view.x0, (bm.height - py) / view.k + view.y0]; }

function drawMap() {
  computeView();
  bx.fillStyle = "#969696"; bx.fillRect(0, 0, bm.width, bm.height);
  if (grid) {
    const [gx, gy] = toPx(grid.x, grid.y + grid.h * grid.res);
    bx.imageSmoothingEnabled = false;
    bx.drawImage(grid.canvas, gx, gy, grid.w * grid.res * view.k, grid.h * grid.res * view.k);
  } else {
    bx.fillStyle = "#000"; bx.font = "14px Arial"; bx.fillText("Waiting for the LiDAR to see the room...", 20, 30);
  }
  // 50 cm grid lines
  bx.strokeStyle = "rgba(0,0,0,0.10)"; bx.lineWidth = 1; bx.fillStyle = "rgba(0,0,0,0.4)"; bx.font = "10px Arial";
  const [vx0, vy1] = fromPx(0, 0), [vx1, vy0] = fromPx(bm.width, bm.height);
  for (let gx2 = Math.ceil(vx0 / 50) * 50; gx2 < vx1; gx2 += 50) { const p = toPx(gx2, 0); bx.beginPath(); bx.moveTo(p[0], 0); bx.lineTo(p[0], bm.height); bx.stroke(); }
  for (let gy2 = Math.ceil(vy0 / 50) * 50; gy2 < vy1; gy2 += 50) { const p = toPx(0, gy2); bx.beginPath(); bx.moveTo(0, p[1]); bx.lineTo(bm.width, p[1]); bx.stroke(); }
  // path
  // zero marker: a cross in a circle with "0"
  { const z = toPx(zeroPt[0], zeroPt[1]);
    bx.strokeStyle = "#000"; bx.lineWidth = 2; bx.beginPath(); bx.arc(z[0], z[1], 13, 0, 2 * Math.PI); bx.stroke();
    bx.beginPath(); bx.moveTo(z[0] - 18, z[1]); bx.lineTo(z[0] + 18, z[1]); bx.moveTo(z[0], z[1] - 18); bx.lineTo(z[0], z[1] + 18); bx.stroke();
    bx.fillStyle = "#000"; bx.font = "bold 12px Arial"; bx.fillText("0", z[0] + 15, z[1] - 13); }
  // the taught route (dotted) / the route being recorded (solid)
  if (teach && (teach.recording ? teach.points.length : teach.saved)) {
    const tp = teach.recording ? teach.points : [[0, 0]].concat(teach.saved.via, [teach.saved.b]);
    bx.strokeStyle = "#000"; bx.lineWidth = 2; bx.setLineDash(teach.recording ? [] : [2, 4]); bx.beginPath();
    tp.forEach((q, i) => { const p = toPx(q[0], q[1]); if (i) bx.lineTo(p[0], p[1]); else bx.moveTo(p[0], p[1]); });
    bx.stroke(); bx.setLineDash([]);
    if (!teach.recording && !running) {
      const p = toPx(teach.saved.b[0], teach.saved.b[1]);
      bx.fillStyle = "#fff"; bx.strokeStyle = "#000"; bx.lineWidth = 3; bx.beginPath(); bx.arc(p[0], p[1], 11, 0, 2 * Math.PI); bx.fill(); bx.stroke();
      bx.fillStyle = "#000"; bx.font = "bold 13px Arial"; bx.fillText("B", p[0] - 4.5, p[1] + 4.5);
    }
  }
  const pth = running ? runPath : (preview || []);
  if (pth.length) {
    bx.strokeStyle = "#000"; bx.lineWidth = 3; bx.setLineDash(running ? [] : [7, 5]); bx.beginPath();
    const s0 = toPx(pose.x, pose.y); bx.moveTo(s0[0], s0[1]);
    pth.forEach(q => { const p = toPx(q[0], q[1]); bx.lineTo(p[0], p[1]); });
    bx.stroke(); bx.setLineDash([]);
  }
  const [ax, ay] = toPx(home[0], home[1]);
  bx.fillStyle = "#000"; bx.beginPath(); bx.arc(ax, ay, 11, 0, 2 * Math.PI); bx.fill();
  bx.fillStyle = "#fff"; bx.font = "bold 13px Arial"; bx.fillText("A", ax - 4.5, ay + 4.5);
  via.forEach((q, i) => {                       // your own corner points
    const [qx, qy] = toPx(q.x, q.y);
    bx.fillStyle = "#000"; bx.beginPath(); bx.arc(qx, qy, 8, 0, 2 * Math.PI); bx.fill();
    bx.fillStyle = "#fff"; bx.font = "bold 11px Arial"; bx.fillText(String(i + 1), qx - 3.5, qy + 4);
  });
  if (B) {
    const [px, py] = toPx(B.x, B.y);
    bx.fillStyle = "#fff"; bx.strokeStyle = "#000"; bx.lineWidth = 3; bx.beginPath(); bx.arc(px, py, 11, 0, 2 * Math.PI); bx.fill(); bx.stroke();
    bx.fillStyle = "#000"; bx.font = "bold 13px Arial"; bx.fillText("B", px - 4.5, py + 4.5);
  }
  // the car, its safety zone and the live LiDAR dots
  const hr = pose.h * Math.PI / 180, sh = Math.sin(hr), ch = Math.cos(hr);
  const toWorld = (f, sd) => [pose.x + f * sh + sd * ch, pose.y + f * ch - sd * sh];   // f = forward, sd = right
  if (lastScan && $("showdots").checked) {
    bx.fillStyle = "#d00";
    for (let a = 0; a < 360; a++) {
      const r = lastScan[a];
      if (!r || r < 12) continue;
      const ar = a * Math.PI / 180, w = toWorld(r * Math.cos(ar) - car.piv, r * Math.sin(ar)), p = toPx(w[0], w[1]);
      bx.fillRect(p[0] - 1, p[1] - 1, 2.5, 2.5);
    }
  }
  if (blockDot) {
    const w = toWorld(blockDot.f - car.piv, blockDot.s), p = toPx(w[0], w[1]);
    bx.strokeStyle = "#ff3b30"; bx.lineWidth = 3; bx.beginPath(); bx.arc(p[0], p[1], 9, 0, 2 * Math.PI); bx.stroke();
  }
  const poly = (pts, fill, stroke) => {
    bx.beginPath();
    pts.forEach((q, i) => { const w = toWorld(q[0], q[1]), p = toPx(w[0], w[1]); if (i) bx.lineTo(p[0], p[1]); else bx.moveTo(p[0], p[1]); });
    bx.closePath(); if (fill) { bx.fillStyle = fill; bx.fill(); } if (stroke) { bx.strokeStyle = stroke; bx.lineWidth = 2; bx.stroke(); }
  };
  const zw = car.hw + car.margin;
  poly([[car.hl, -zw], [car.hl + car.avoid, -zw], [car.hl + car.avoid, zw], [car.hl, zw]],
       "rgba(0,0,0,0.08)", "rgba(0,0,0,0.5)");                                   // safety zone
  poly([[car.hl, -car.hw], [car.hl, car.hw], [-car.hl, car.hw], [-car.hl, -car.hw]],
       "rgba(0,0,0,0.55)", "#000");                                              // the car
  const nose = toWorld(car.hl, 0), np = toPx(nose[0], nose[1]), cp = toPx(pose.x, pose.y);
  bx.fillStyle = "#fff"; bx.beginPath(); bx.arc(cp[0], cp[1], 3, 0, 2 * Math.PI); bx.fill();   // white line = front of the car
  bx.strokeStyle = "#fff"; bx.lineWidth = 2; bx.beginPath(); bx.moveTo(cp[0], cp[1]); bx.lineTo(np[0], np[1]); bx.stroke();
  // FRONT arrow in front of the car's nose
  const tip = toPx(...toWorld(car.hl + 22, 0)), l1 = toPx(...toWorld(car.hl + 6, -9)), r1 = toPx(...toWorld(car.hl + 6, 9));
  bx.fillStyle = "#000"; bx.beginPath(); bx.moveTo(tip[0], tip[1]); bx.lineTo(l1[0], l1[1]); bx.lineTo(r1[0], r1[1]); bx.closePath(); bx.fill();
  const lab = toPx(...toWorld(car.hl + 34, 0));
  bx.font = "bold 11px Arial"; bx.textAlign = "center"; bx.lineWidth = 3; bx.strokeStyle = "#fff";
  bx.strokeText("FRONT", lab[0], lab[1] + 4); bx.fillText("FRONT", lab[0], lab[1] + 4); bx.textAlign = "start";
}

function showB(msg, bad) {
  const el = $("binfo");
  el.style.color = bad ? "#ff8a80" : "";
  if (msg) { el.textContent = msg; return; }
  if (!B) { el.textContent = "Tap a free place on the map to choose point B."; return; }
  const dist = Math.hypot(B.x, B.y), ang = Math.atan2(B.x, B.y) * 180 / Math.PI;
  el.textContent = "B is " + Math.round(Math.abs(B.x)) + " cm " + (B.x >= 0 ? "right" : "left") + " and " +
    Math.round(B.y) + " cm " + (B.y >= 0 ? "forward" : "back") + " of A  (straight line " + Math.round(dist) + " cm)";
}

function viaArg() { return via.length ? "&via=" + via.map(p => p.x + "," + p.y).join(";") : ""; }
async function previewPath() {
  if (!B || running) return;
  try {
    const r = await (await fetch("/plan?x=" + B.x + "&y=" + B.y + viaArg())).json();
    if (r.ok) { preview = r.path; if (r.b && (r.b[0] !== B.x || r.b[1] !== B.y)) { B = { x: r.b[0], y: r.b[1] }; save("pointB", JSON.stringify(B)); } showB(via.length ? "Your own way: " + via.length + " corner(s), then B. Path: " + Math.round(r.length) + " cm. The car comes back the same way." : "B is OK. Path: " + Math.round(r.length) + " cm" + (r.path.length > 1 ? ", " + (r.path.length - 1) + " corner(s) to go round obstacles." : ", straight."), false); }
    else { preview = null; showB("Cannot go to B: " + r.error, true); }
  } catch (e) {}
  drawMap();
}
function pickB(ev) {
  ev.preventDefault();
  if ($("godel").style.display === "none") return;      // tapping B is switched off (use Teach a route)
  const r = bm.getBoundingClientRect();
  const px = (ev.clientX - r.left) * bm.width / r.width, py = (ev.clientY - r.top) * bm.height / r.height;
  const [x, y] = fromPx(px, py);
  const p = { x: Math.round(x), y: Math.round(y) };
  if ($("ownway").checked && B) via.push(B);   // the old B becomes a corner, the new tap is B
  if (!$("ownway").checked) via = [];
  B = p;
  save("pointB", JSON.stringify(B)); save("viaPts", JSON.stringify(via)); preview = null; showB(); drawMap(); previewPath();
}
bm.addEventListener("click", pickB);
$("clearb").onclick = () => { B = null; via = []; save("viaPts", "[]"); preview = null; save("pointB", "null"); showB(); drawMap(); };
$("godel").onclick = async () => {
  if (!B) { showB("First tap the map to choose point B."); return; }
  try {
    const r = await (await fetch("/delivery/go?x=" + B.x + "&y=" + B.y + viaArg())).json();
    if (!r.ok && r.error) showB("Cannot start: " + r.error, true);
  } catch (e) { showB("cannot reach the robot", true); }
};
$("showdots").onchange = () => drawMap();
$("ownway").checked = via.length > 0;
$("ownway").onchange = () => {
  via = []; save("viaPts", "[]");
  if ($("ownway").checked) { B = null; preview = null; save("pointB", "null"); showB("Tap corner 1, corner 2, ... and last of all point B."); }
  else previewPath();
  drawMap();
};
$("atA").onclick = () => { fetch("/position/reset").catch(() => {}); grid = null; preview = null; };
showB(); drawMap();

async function pollGrid() {
  try {
    const g = await (await fetch("/gridmap")).json();
    if (g.empty) { grid = null; }
    else {
      const bytes = Uint8Array.from(atob(g.data), c => c.charCodeAt(0));
      const cvs = document.createElement("canvas"); cvs.width = g.w; cvs.height = g.h;
      const c2 = cvs.getContext("2d"), img = c2.createImageData(g.w, g.h);
      for (let r = 0; r < g.h; r++) for (let c = 0; c < g.w; c++) {
        const v = bytes[(g.h - 1 - r) * g.w + c], o = (r * g.w + c) * 4, col = COL[v];
        img.data[o] = col[0]; img.data[o + 1] = col[1]; img.data[o + 2] = col[2]; img.data[o + 3] = 255;
      }
      c2.putImageData(img, 0, 0);
      grid = { res: g.res, x: g.x, y: g.y, w: g.w, h: g.h, canvas: cvs };
    }
    drawMap();
  } catch (e) {}
  setTimeout(pollGrid, 1000);
}
pollGrid();
setInterval(previewPath, 3000);

// ---------- video ----------
$("video").src = "/video";

// ---------- status ----------
async function poll() {
  try {
    const s = await (await fetch("/status")).json();
    $("mode").textContent = s.mode; $("ml").textContent = s.left; $("mr").textContent = s.right;
    MODES.forEach(m => $("m_" + m).classList.toggle("active", m === s.mode));
    $("reason").textContent = s.reason || "-";
    if (s.car) car = s.car;
    teach = s.teach || null;
    if (s.zero) zeroPt = s.zero;
    if (teach) $("tInfo").textContent = teach.recording ? "RECORDING - drive to B with W A S D, then press 2"
      : teach.saved ? "Saved route: " + teach.saved.via.length + " corner(s). Put the car on A (same direction) and press 3." : "No route yet: put the car on A and press 1.";
    blockDot = s.block_dot || null;
    if (firstPoll) { firstPoll = false; safetyWanted = !!s.manual_safety; $("safety").checked = safetyWanted; }
    running = !!(s.delivery && ["going", "waiting", "returning", "settling"].includes(s.delivery.phase));
    if (s.delivery && s.delivery.home) home = s.delivery.home;
    const phNow = s.delivery ? s.delivery.phase : "";
    if (lastPhase === "waiting" && (phNow === "returning" || phNow === "settling")) showToast("DELIVERY DONE ✓  going back to A");
    if ((lastPhase === "returning" || lastPhase === "settling") && phNow === "done")
      showToast((s.delivery.last_result || "").startsWith("completed") ? "Back at A ✓" : "Stopped: " + (s.delivery.last_result || ""));
    lastPhase = phNow;
    const ph = s.delivery ? s.delivery.phase : "", bn = $("banner");
    let msg = ph === "going" ? "Going to B..." : ph === "waiting" ? "At B - hold your hand over the gesture sensor"
      : (ph === "returning" || ph === "settling") ? "DELIVERY DONE ✓ - going back to A" : (ph === "done" && (s.delivery.last_result || "").startsWith("completed")) ? "Back at A - delivery complete" : "";
    if (s.trip && s.mode === "camera") {
      const tp = s.trip.phase, col = s.trip.leg === "B" ? s.trip.b : s.trip.a;
      msg = tp === "wait" ? "At B - hold your hand over the gesture sensor"
          : s.trip.leg === "B" ? "Camera trip: going to B (" + col + " paper)" : "DELIVERY DONE ✓ - going back to A (" + col + " paper)";
      if (lastTrip === "wait" && tp !== "wait") showToast("DELIVERY DONE ✓  going back to A");
      lastTrip = tp;
    } else if (lastTrip && lastTrip !== "done" && s.trip && s.trip.phase === "done" && (s.trip.result || "").startsWith("completed")) {
      showToast("Back at A ✓"); lastTrip = "done";
    }
    const seen = (s.markers_seen || []).length ? "   [camera sees: " + s.markers_seen.join(", ") + " paper]" : "";
    const gs = (s.gesture_seen ? "   (gesture sensor saw: " + s.gesture_seen + ")" : "") + seen;
    bn.style.display = (msg || gs) ? "block" : "none"; bn.textContent = (msg || "") + gs;
    runPath = (s.delivery && s.delivery.path) || [];
    if (s.sound) { soundOn = !!s.sound.enabled; $("snd").textContent = "Sound check: " + (soundOn ? "ON" : "OFF"); }
    const d = s.distances || {};
    $("df").textContent = d.front !== undefined ? Math.round(d.front) : "-";
    $("dl").textContent = d.left !== undefined ? Math.round(d.left) : "-";
    $("dr").textContent = d.right !== undefined ? Math.round(d.right) : "-";
    $("lidarok").textContent = (s.lidar ? "LiDAR OK" : "LiDAR not working") +
      (s.lidar_turn ? " - LiDAR is mounted turned " + s.lidar_turn + " deg, the code turns its readings back (front of the map = front of the car)" : "") +
      (s.lidar_flip ? " (left/right flipped)" : "");
    const cam = s.camera || {};
    $("cam").textContent = "camera: " + (cam.on ? "on" : "off") +
      (cam.objects && cam.objects.length ? "  sees: " + cam.objects.join(", ") : "") +
      (cam.blocked ? "  (object close in front)" : "");
    const parts = [];
    if (s.gesture) parts.push("gesture: " + (typeof s.gesture === "string" ? s.gesture : (s.gesture.name || JSON.stringify(s.gesture))));
    if (s.mic_level !== null && s.mic_level !== undefined) parts.push("mic level: " + s.mic_level + (s.mic_floor !== null ? " (background " + s.mic_floor + ")" : " (calibrating...)") + (s.mic_last ? " last: " + s.mic_last : ""));
    if (s.delivery && s.delivery.phase && s.delivery.phase !== "idle") parts.push("delivery: " + s.delivery.phase);
    if (s.sound && s.sound.paused) parts.push("PAUSED (clap or alarm)");
    if (s.study && s.study.active) parts.push("battery study running: " + s.study.label);
    if (s.last_event) parts.push("last event: " + s.last_event);
    $("extra").textContent = parts.join("   |   ");
  } catch (e) { $("reason").textContent = "cannot reach the robot"; }
  setTimeout(poll, 400);
}
async function pollScan() {
  try { const m = await (await fetch("/map")).json(); lastScan = m.scan; pose = m.pose; drawMap(); } catch (e) {}
  setTimeout(pollScan, 150);
}
poll(); pollScan();
</script>
</body>
</html>
"""


app = Flask(__name__)
robot = None

COMMANDS = {
    "forward": lambda s: (s, s),
    "backward": lambda s: (-s, -s),
    "left": lambda s: (-s, s),
    "right": lambda s: (s, -s),
    "forward_left": lambda s: (s // 3, s),
    "forward_right": lambda s: (s, s // 3),
    "stop": lambda s: (0, 0),
}


@app.route("/cmd/<name>")
def cmd(name):
    """Simple commands, e.g.  /cmd/forward   /cmd/left?speed=70   /cmd/stop"""
    name = name.lower()
    if name in ("auto", "manual", "a2b", "delivery", "halt"):
        robot.set_mode("stop" if name == "halt" else name)
        return jsonify(ok=True, mode=robot.mode)
    if name not in COMMANDS:
        return jsonify(ok=False, error="unknown command", commands=list(COMMANDS)), 400
    speed = int(request.args.get("speed", config.DRIVE_SPEED))
    l, r = COMMANDS[name](max(0, min(100, speed)))
    robot.drive_manual(l, r)
    return jsonify(ok=True, left=l, right=r)


@app.route("/drive")
def drive():
    """Tank-style:  /drive?l=60&r=60   (each -100..100)"""
    l = int(float(request.args.get("l", 0)))
    r = int(float(request.args.get("r", 0)))
    robot.drive_manual(max(-100, min(100, l)), max(-100, min(100, r)))
    return jsonify(ok=True)


@app.route("/mode/<m>")
def mode(m):
    return jsonify(ok=robot.set_mode(m.lower()), mode=robot.mode)


@app.route("/delivery/start")
def delivery_start():
    return jsonify(ok=robot.start_delivery())


def _read_points():
    """x, y = point B;  via = your own points before B: "x1,y1;x2,y2" (optional)"""
    x = float(request.args["x"])
    y = float(request.args["y"])
    via = []
    for part in request.args.get("via", "").split(";"):
        if part.strip():
            a, b = part.split(",")
            via.append((float(a), float(b)))
    return x, y, via


def _make_path(x, y, via):
    pose = robot.pose()
    if via:
        return plan_via(robot.gmap, (pose[0], pose[1]), via + [(x, y)])
    return plan(robot.gmap, (pose[0], pose[1]), (x, y))


@app.route("/delivery/go")
def delivery_go():
    """/delivery/go?x=60&y=150[&via=20,50;40,90]   x = cm right of A, y = cm in front of A"""
    try:
        x, y, via = _read_points()
    except (KeyError, ValueError):
        return jsonify(ok=False, error="use /delivery/go?x=60&y=150"), 400
    if robot.delivery.active():
        return jsonify(ok=False, error="a delivery is already running"), 409
    pose = robot.pose()
    if not via and ((x - pose[0]) ** 2 + (y - pose[1]) ** 2) ** 0.5 < 20:
        return jsonify(ok=False, error="B is too close to the car (less than 20 cm)"), 400
    path, err = _make_path(x, y, via)
    if not path:
        return jsonify(ok=False, error=err), 400
    x, y = path[-1]                     # B may have been moved off a wall to the nearest free place
    if via:
        return jsonify(ok=robot.start_delivery((x, y), via, path))
    robot.plans.prime((x, y), path, time.time())
    return jsonify(ok=robot.start_delivery((x, y)))


@app.route("/plan")
def plan_preview():
    """/plan?x=60&y=150[&via=...] - the path the car would take to B (for the map)"""
    try:
        x, y, via = _read_points()
    except (KeyError, ValueError):
        return jsonify(ok=False, error="use /plan?x=60&y=150"), 400
    path, err = _make_path(x, y, via)
    if not path:
        return jsonify(ok=False, error=err)
    pose = robot.pose()
    return jsonify(ok=True, path=[[round(a, 1), round(b, 1)] for a, b in path], b=[round(path[-1][0]), round(path[-1][1])],
                   length=round(path_length((pose[0], pose[1]), path)))


@app.route("/gridmap")
def gridmap():
    """the map the LiDAR has built (cropped to the known part): 0 unknown, 1 free, 2 wall/box"""
    c = robot.gmap.crop()
    if c is None:
        return jsonify(empty=True)
    import base64
    c["data"] = base64.b64encode(c["data"]).decode()
    c["x"], c["y"] = float(c["x"]), float(c["y"])
    return jsonify(c)


@app.route("/safety")
def safety():
    """/safety?on=0  - let the car drive by W A S D even when the LiDAR says something is in front"""
    robot.manual_safety = request.args.get("on", "1") != "0"
    return jsonify(ok=True, on=robot.manual_safety)


@app.route("/lidar/learn_body")
def learn_body():
    """take everything away from the car (40 cm), then call this: the LiDAR learns which close
    readings are the car itself and ignores them"""
    if not robot.lidar_ok():
        return jsonify(ok=False, error="the LiDAR is not working")
    n = robot.lidar.learn_body()
    print("[lidar] learned the car's own body: %d angles ignored" % n)
    return jsonify(ok=True, angles=n)


@app.route("/zero")
def zero_here():
    """mark where the car is now as the zero point (0) on the map"""
    x, y, h = robot.pose()
    robot.zero = (x, y, h)
    robot.last_event = "zero point set at the car"
    return jsonify(ok=True)


@app.route("/map/reset")
def map_reset():
    """throw the map away and start a new one; the car is at zero (0) now"""
    if robot.delivery.active():
        return jsonify(ok=False, error="stop the delivery first")
    robot.reset_position()
    robot.zero = (0.0, 0.0, 0.0)
    robot.last_event = "map reset - the car is at zero"
    return jsonify(ok=True)


@app.route("/teach/start")
def teach_start():
    robot.teach_start()
    return jsonify(ok=True)


@app.route("/teach/b")
def teach_b():
    ok, err = robot.teach_save_b()
    return jsonify(ok=ok, error=err)


@app.route("/teach/run")
def teach_run():
    ok, err = robot.teach_run()
    return jsonify(ok=ok, error=err)


@app.route("/position/reset")
def position_reset():
    """the car is at A now (use this after you move the car by hand)"""
    if robot.delivery.active():
        return jsonify(ok=False, error="a delivery is running"), 409
    robot.reset_position()
    return jsonify(ok=True)


@app.route("/delivery/received")
def delivery_received():
    if robot.mode == "camera":
        ok = robot.trip.confirm("Received button")
        if ok:
            robot.last_event = "DELIVERY DONE (Received button) - going back to A"
        return jsonify(ok=ok)
    ok = robot.delivery.confirm("web page")
    if ok:
        robot.last_event = "DELIVERY DONE (Received button) - going back to A"
        print("\n   DELIVERY DONE  -  going back to point A\n")
    if ok:
        robot.last_event = "delivery received (web page)"
    return jsonify(ok=ok)


@app.route("/sound/resume")
def sound_resume():
    robot.sound.resume()
    return jsonify(ok=True)


@app.route("/sound/enable")
def sound_enable():
    robot.sound.enabled = request.args.get("on", "1") == "1"
    if not robot.sound.enabled:
        robot.sound.resume()
    return jsonify(ok=True, enabled=robot.sound.enabled)


@app.route("/study/start")
def study_start():
    """/study/start?label=speed 60&v=7.8   (v = battery volts from the multimeter)"""
    return jsonify(ok=robot.study.start_run(request.args.get("label", ""), request.args.get("v")))


@app.route("/study/stop")
def study_stop():
    """/study/stop?v=7.2   (v = battery volts from the multimeter)"""
    return jsonify(ok=robot.study.stop_run("stopped by user", request.args.get("v")))


@app.route("/logs/<path:name>")
def logs(name):
    return send_from_directory(LOG_DIR, name, as_attachment=name.endswith(".csv"))


@app.route("/status")
def status():
    return jsonify(robot.status())


@app.route("/map")
def map_data():
    """LiDAR scan + the car's estimated position taken at the same moment (for the map)"""
    o = robot.pose()
    scan = robot.lidar.scan_cm() if robot.lidar else [0] * 360
    return jsonify(scan=scan, pose={"x": round(o[0], 1), "y": round(o[1], 1), "h": round(o[2], 1)})


@app.route("/scan")
def scan():
    """360 LiDAR distances in cm (index = degree, 0 = front, 0 = no reading)"""
    return jsonify(robot.lidar.scan_cm() if robot.lidar else [0] * 360)


@app.route("/video")
def video():
    if not robot.cam:
        return "camera offline", 503

    def gen():
        while True:
            frame = robot.cam.jpeg if robot.cam else None
            if frame:
                yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + frame + b"\r\n")
            time.sleep(1 / 15)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.route("/")
def index():
    # the dashboard page is inside this file (PAGE above), so no web/index.html is needed
    return Response(PAGE, mimetype="text/html")


def my_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "<pi-ip>"


if __name__ == "__main__":
    robot = Robot()
    print("\n=== Robot ready ===")
    print("Open on the phone / laptop:  http://%s:%d" % (my_ip(), config.WEB_PORT))
    print("Video stream:                http://%s:%d/video\n" % (my_ip(), config.WEB_PORT))
    try:
        app.run(host="0.0.0.0", port=config.WEB_PORT, threaded=True, use_reloader=False)
    except KeyboardInterrupt:
        pass
    finally:
        print("Stopping...")
        robot.shutdown()
