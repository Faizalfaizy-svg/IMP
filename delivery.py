# =====================================================================
#  delivery.py  -  DELIVERY: go to the customer, wait, come back.
#  (LiDAR only - no GPS.)
#
#  Steps (phases):
#    going      drive forward to the object in front (the "customer") and
#               stop DELIVERY_STOP_CM away. The time is measured.
#    waiting    stopped. The receiver swipes a hand over the gesture sensor
#               (or presses "Received" on the web page).
#               After DELIVERY_WAIT_SECONDS it goes back anyway.
#    turning    spins on the spot for DELIVERY_TURN_SECONDS (about 180 deg)
#    returning  drives straight back for the same time it took to go
#    done       one line is added to logs/deliveries.csv
#
#  Put the car at A, with the "customer" (a box) in front of it.
#
#  MAP VERSION: start(d, target=(x, y)) - you tap point B on the web page.
#  Then "going" = turn + drive to B, "returning" = turn + drive back to A
#  (see route.py).  Without a target the old behaviour above is used.
# =====================================================================
import csv
import os
import time

import config
from navigation import AToB
from route import Route

HEADER = ["started", "result", "confirmed_by", "go_seconds", "wait_seconds",
          "turn_seconds", "return_seconds", "total_seconds", "start_front_cm",
          "stop_front_cm"]


class Delivery:
    def __init__(self, log_dir):
        self.csv_path = os.path.join(log_dir, "deliveries.csv")
        self.leg = AToB()
        self.phase = "idle"
        self.t = {}
        self.confirmed_by = ""
        self.go_seconds = 0.0
        self.last_result = ""
        self.start_front = 0.0
        self.stop_front = 0.0
        self.target = None      # (x, y) in cm from A, or None = object in front
        self.route = None
        self.home = (0.0, 0.0, 0.0)   # where the car really started (x, y, heading)
        self.home_tries = 0
        self.via = []
        self.fixed = None

    # ---------- control ----------
    def start(self, d, target=None, home=(0.0, 0.0, 0.0), via=None):
        """via = your own points [(x, y), ...] before B, or None = the car finds the way"""
        self.home = tuple(home)
        self.via = [tuple(p) for p in via] if via else []
        self.fixed = None
        self.home_tries = 0
        self.phase = "going"
        self.t = {"start": time.time()}
        self.confirmed_by = ""
        self.start_front = d["front"]
        self.stop_front = d["front"]
        self.leg.start(d)
        self.target = target
        self.route = Route.outbound(*target) if target else None

    def _path(self, plans, pose, now):
        """the planned path (from the map) to where the route is going"""
        if plans is None or self.route is None:
            return None
        if self.fixed is not None:
            return self.fixed                 # your own route: follow it, do not re-plan
        return plans.get((self.route.fx, self.route.fy), pose, now)

    def _begin_return(self, now):
        self.t["confirmed"] = now
        if self.route:                      # map version: drive back to A (avoiding obstacles)
            self.route = Route.back(self.home)
            if self.via:                      # your own route: come back the same way
                self.fixed = list(reversed(self.via)) + [(self.home[0], self.home[1])]
            self.t["return_start"] = now
            self.phase = "returning"
        else:
            self.t["turn_start"] = now
            self.phase = "turning"

    def active(self):
        return self.phase in ("going", "waiting", "turning", "returning", "settling")

    def confirm(self, who):
        if self.phase == "waiting":
            self.confirmed_by = who
            self._begin_return(time.time())
            return True
        return False

    def cancel(self, why):
        if self.active():
            self._log("cancelled (%s)" % why)
        self.phase = "idle"

    # ---------- called 20x per second by the robot ----------
    def step(self, d, scan=None, pose=(0.0, 0.0, 0.0), plans=None):
        now = time.time()

        if self.phase == "going" and self.route:
            l, r, why, fin = self.route.step(pose, d, scan, now, self._path(plans, pose, now))
            if self.route.failed:
                tx, ty = self.target
                if ((pose[0] - tx) ** 2 + (pose[1] - ty) ** 2) ** 0.5 < config.DELIVERY_CLOSE_ENOUGH_CM:
                    fin = True                    # blocked, but already next to B: count it as arrived
                else:
                    self._log("failed (%s)" % self.route.failed)
                    self.phase = "done"
                    return 0, 0, "Delivery stopped: " + self.route.failed
            if fin:
                print("[delivery] ARRIVED at B - waiting for a hand over the gesture sensor")
                self.go_seconds = max(1.0, now - self.t["start"])
                self.stop_front = d["front"]
                self.phase = "waiting"
                self.t["arrived"] = now
                return 0, 0, "Delivered - waiting for the receiver"
            return l, r, "Delivering: " + why

        if self.phase == "going":
            l, r, why = self.leg.step(d, stop_cm=config.DELIVERY_STOP_CM)
            if self.leg.done:
                self.stop_front = d["front"]
                if self.leg.ended_because != "reached B":
                    self._log("failed (%s)" % self.leg.ended_because)
                    self.phase = "done"
                    return 0, 0, "Delivery stopped: " + self.leg.ended_because
                self.go_seconds = max(1.0, self.leg.run_seconds)
                self.phase = "waiting"
                self.t["arrived"] = now
                return 0, 0, "Delivered - waiting for the receiver"
            return l, r, "Delivering: " + why

        if self.phase == "waiting":
            left = config.DELIVERY_WAIT_SECONDS - (now - self.t["arrived"])
            if left > 0:
                return 0, 0, "Arrived - swipe a hand over the gesture sensor or press Received (%d s)" % left
            self.confirmed_by = "nobody (timed out)"
            self._begin_return(now)

        if self.phase == "turning":
            if now - self.t["turn_start"] < config.DELIVERY_TURN_SECONDS:
                return config.TURN_SPEED, -config.TURN_SPEED, "Turning round"
            self.phase = "returning"
            self.t["return_start"] = now

        if self.phase == "returning" and self.route:
            l, r, why, fin = self.route.step(pose, d, scan, now, self._path(plans, pose, now))
            if self.route.failed:
                self._log("failed on the way back (%s)" % self.route.failed)
                self.phase = "done"
                return 0, 0, "Delivery stopped: " + self.route.failed
            if fin:
                self.phase = "settling"           # stand still, let the LiDAR check where A really is
                self.t["settle"] = now
                return 0, 0, "Checking the start point..."
            return l, r, why

        if self.phase == "settling":
            if now - self.t["settle"] < config.HOME_SETTLE_SECONDS:
                return 0, 0, "Checking the start point..."
            dx, dy = pose[0] - self.home[0], pose[1] - self.home[1]
            dh = abs((pose[2] - self.home[2] + 180.0) % 360.0 - 180.0)
            if (dx * dx + dy * dy) ** 0.5 > config.HOME_TOLERANCE_CM or dh > 8:
                if self.home_tries < config.HOME_MAX_TRIES:
                    self.home_tries += 1
                    self.route = Route.back(self.home)   # not there yet: drive the last bit again
                    self.fixed = None
                    self.phase = "returning"
                    return 0, 0, "Not exactly at A yet - correcting (%d)" % self.home_tries
            self.t["back"] = now
            self._log("completed")
            self.phase = "done"
            return 0, 0, "Back at the start - delivery complete"

        if self.phase == "returning":
            left = self.go_seconds - (now - self.t["return_start"])
            l, r, why, blocked = self.leg.drive_back(d, left)
            if left <= 0 or blocked:
                self.t["back"] = now
                self._log("completed" if left <= 0 else "completed (stopped early - blocked)")
                self.phase = "done"
                return 0, 0, "Back at the start - delivery complete"
            return l, r, why

        return 0, 0, "Delivery idle"

    # ---------- log ----------
    def _log(self, result):
        t, now = self.t, time.time()
        start = t.get("start", now)

        def span(a, b):
            return round(t[b] - t[a]) if a in t and b in t else ""
        row = {
            "started": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(start)),
            "result": result,
            "confirmed_by": self.confirmed_by,
            "go_seconds": round(self.go_seconds, 1) if self.go_seconds else "",
            "wait_seconds": span("arrived", "confirmed"),
            "turn_seconds": config.DELIVERY_TURN_SECONDS,
            "return_seconds": span("return_start", "back"),
            "total_seconds": round(now - start),
            "start_front_cm": round(self.start_front),
            "stop_front_cm": round(self.stop_front),
        }
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=HEADER)
            if new:
                w.writeheader()
            w.writerow(row)
        self.last_result = "%s, %s s, confirmed by %s" % (result, row["total_seconds"], self.confirmed_by or "-")

    def status(self):
        left = 0
        if self.phase == "waiting":
            left = max(0, int(config.DELIVERY_WAIT_SECONDS - (time.time() - self.t["arrived"])))
        return {"phase": self.phase, "wait_left": left, "last_result": self.last_result,
                "target": list(self.target) if self.target else None,
                "home": [round(v, 1) for v in self.home],
                "path": [[round(a, 1), round(b, 1)] for a, b in self.route.wps] if self.route else []}
