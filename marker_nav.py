# =====================================================================
#  marker_nav.py  -  CAMERA + LiDAR delivery.
#
#  Point B = a box with a coloured paper (config.MARKER_B_COLOUR).
#  Point A = a box with a paper of another colour (config.MARKER_A_COLOUR).
#
#  CAMERA  finds the paper and keeps it in the middle of the picture.
#  LiDAR   says how close the front of the car is - stop at the paper,
#          and go round anything else that is in the way.
#
#  1. find B   turn a little, stop, look ... until the camera sees the B paper
#  2. go to B  drive to it (turn a little whenever it is off-centre)
#  3. wait     hand over the gesture sensor (or Received button) = DELIVERY DONE
#  4. find A   turn until the camera sees the A paper
#  5. go to A  drive to it, stop.  Finished.
# =====================================================================
import time

import config
from route import points, spin_room, tail_gap


class MarkerTrip:
    def __init__(self):
        self.phase = "idle"
        self.leg = "B"
        self.result = ""
        self.t0 = 0.0
        self.sub_until = 0.0
        self.sub = ""
        self.searched = 0.0          # degrees turned while searching
        self.search_dir = 1
        self.lost_since = None
        self.last_cx = 0.0
        self.pts = None
        self.avoid_side = None

    # ---------- control ----------
    def start(self):
        self.phase, self.leg, self.result = "find", "B", ""
        self.avoid_side = None
        self.t0 = time.time()
        self._reset_search(1)
        print("[camera trip] started - looking for the %s paper (point B)" % config.MARKER_B_COLOUR)

    def cancel(self, why="cancelled"):
        if self.phase not in ("idle", "done"):
            self.result = why
            print("[camera trip] " + why)
        self.phase = "idle"

    def active(self):
        return self.phase in ("find", "go", "avoid", "wait")

    def confirm(self, who):
        """hand on the gesture sensor / Received button"""
        if self.phase != "wait":
            return False
        self.leg = "A"
        self.phase = "find"
        self.avoid_side = None
        self._reset_search(1)
        print("\n==============================================")
        print("   DELIVERY DONE (%s) - going back to point A" % who)
        print("==============================================\n")
        return True

    def colour(self):
        return config.MARKER_B_COLOUR if self.leg == "B" else config.MARKER_A_COLOUR

    def status(self):
        return {"phase": self.phase, "leg": self.leg, "result": self.result,
                "b": config.MARKER_B_COLOUR, "a": config.MARKER_A_COLOUR}

    # ---------- helpers ----------
    def _reset_search(self, direction):
        self.searched = 0.0
        self.search_dir = direction
        self.sub, self.sub_until = "look", time.time() + config.MARKER_LOOK_PAUSE

    def _spin(self, sign):
        return sign * config.TURN_SPEED, -sign * config.TURN_SPEED

    def _room(self, sign):
        """can the car turn a bit on the spot without touching anything? (LiDAR)"""
        if self.pts is None:
            return True
        return spin_room(self.pts, sign * (config.ROUTE_DEG_PER_SEC * config.MARKER_TURN_PULSE + 10.0))

    def _pulse(self, sign, now, why):
        """turn a little, then stand still and look (the picture is sharp when the car is still)"""
        if self.sub == "back" and now < self.sub_until:
            return -config.DRIVE_SPEED, -config.DRIVE_SPEED, "No room to turn - backing up a little"
        if self.sub == "back":
            self.sub, self.sub_until = "look", now
        if self.sub == "turn" and now < self.sub_until:
            l, r = self._spin(self.sub_sign)
            return l, r, why
        if self.sub == "turn":
            self.sub, self.sub_until = "look", now + config.MARKER_LOOK_PAUSE
        if self.sub == "look" and now < self.sub_until:
            return 0, 0, why
        if not self._room(sign):
            if self.pts is not None and tail_gap(self.pts) > 12:
                self.sub, self.sub_until = "back", now + 12.0 / config.ROUTE_CM_PER_SEC
                return -config.DRIVE_SPEED, -config.DRIVE_SPEED, "No room to turn - backing up a little"
            if self._room(-sign):
                sign = -sign
            else:
                return 0, 0, "No room to turn - move something away from the car"
        self.sub, self.sub_until, self.sub_sign = "turn", now + config.MARKER_TURN_PULSE, sign
        self.searched += config.ROUTE_DEG_PER_SEC * config.MARKER_TURN_PULSE
        l, r = self._spin(sign)
        return l, r, why

    # ---------- 20x per second ----------
    def step(self, d, cam, scan=None):
        now = time.time()
        self.pts = points(scan) if scan else None
        if self.phase in ("idle", "done"):
            return 0, 0, "camera trip: " + (self.result or "idle")
        if self.phase == "wait":
            return 0, 0, "At B - hold your hand over the gesture sensor"
        if cam is None:
            self.phase, self.result = "done", "stopped: the camera is not working"
            return 0, 0, self.result
        colour = self.colour()
        m = cam.marker(colour)
        front = d.get("front", 1200.0)
        name = "B" if self.leg == "B" else "A"

        # ------------------------------------------------ find the paper
        if self.phase == "find":
            if m and self.sub == "look":
                self.phase, self.lost_since = "go", None
                self.sub, self.sub_until = "look", now
                return 0, 0, "Found the %s paper (point %s)" % (colour, name)
            if self.searched > 360.0 * config.MARKER_SEARCH_TURNS:
                self.phase = "done"
                self.result = "stopped: could not find the %s paper (point %s)" % (colour, name)
                print("[camera trip] " + self.result)
                return 0, 0, self.result
            return self._pulse(self.search_dir, now, "Looking for the %s paper (point %s)..." % (colour, name))

        # ------------------------------------------------ go round an obstacle
        if self.phase == "avoid":
            if self.sub == "away" and now < self.sub_until and not self._room(self.avoid_dir):
                self.sub_until = now                      # no room to turn further
            if self.sub == "away" and now < self.sub_until:
                l, r = self._spin(self.avoid_dir)
                return l, r, "Obstacle in front - turning away"
            if self.sub == "away":
                self.sub, self.sub_until = "past", now + config.MARKER_PAST_CM / float(config.ROUTE_CM_PER_SEC)
            if self.sub == "past" and now < self.sub_until and front > config.MARKER_STOP_CM + 10:
                t = config.ROUTE_TRIM
                return config.DRIVE_SPEED + t, config.DRIVE_SPEED - t, "Going past the obstacle"
            self.phase = "find"
            self._reset_search(-self.avoid_dir)          # look back towards the paper
            return 0, 0, "Looking for the paper again"

        # ------------------------------------------------ drive to the paper
        if self.phase == "go":
            if m is None:
                if self.lost_since is None:
                    self.lost_since = now
                if now - self.lost_since > 1.0:
                    self.phase = "find"
                    self._reset_search(1 if self.last_cx >= 0 else -1)
                    return 0, 0, "Lost the paper - looking again"
                return 0, 0, "Lost the paper..."
            self.lost_since = None
            self.last_cx = m["cx"]
            close = front < config.MARKER_STOP_CM
            big = m["area"] >= config.MARKER_NEAR_AREA
            if big or (close and abs(m["cx"]) < 0.45 and m["area"] >= config.MARKER_NEAR_AREA * 0.3):
                return self._arrived(name)
            if close:                                   # something else is in the way
                self.phase, self.sub = "avoid", "away"
                if self.avoid_side is None:       # keep going round the SAME side, so the car walks round it
                    self.avoid_side = 1 if d.get("right", 0) >= d.get("left", 0) else -1
                self.avoid_dir = self.avoid_side
                self.sub_until = now + config.MARKER_AVOID_DEG / float(config.ROUTE_DEG_PER_SEC)
                return 0, 0, "Obstacle in front (%.0f cm) - going round" % front
            if abs(m["cx"]) > config.MARKER_CENTRE:
                return self._pulse(1 if m["cx"] > 0 else -1, now, "Turning towards the paper")
            self.sub = "look"
            t = config.ROUTE_TRIM
            steer = int(m["cx"] * 12)
            return (config.DRIVE_SPEED + t + steer, config.DRIVE_SPEED - t - steer,
                    "Driving to point %s (paper %.0f%% of picture, front %.0f cm)" % (name, m["area"] * 100, front))
        return 0, 0, ""

    def _arrived(self, name):
        if name == "B":
            self.phase = "wait"
            print("[camera trip] ARRIVED at B - waiting for a hand over the gesture sensor")
            return 0, 0, "At B - hold your hand over the gesture sensor"
        self.phase = "done"
        self.result = "completed, %d s" % (time.time() - self.t0)
        print("[camera trip] back at A - " + self.result)
        return 0, 0, "Back at A - delivery complete"
