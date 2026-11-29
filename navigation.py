# =====================================================================
#  navigation.py  -  the autonomous "brain" (LiDAR + camera only).
#
#  Two parts:
#   Navigator  - AUTO mode: drive forward and avoid obstacles.
#   AToB       - A to B mode: drive straight to the object in front
#                (point B), stay in the middle between the walls, stop.
#                DELIVERY also uses AToB.
#
#  Navigator priority (highest first):
#    1. finish an escape move (reverse, then turn) if one is running
#    2. front obstacle very close  -> start escape move
#    3. front obstacle near / camera sees big object -> steer away
#    4. side wall too close -> veer away from it
#    5. otherwise -> drive forward
# =====================================================================
import time

import config


def clamp(v, lo=-100, hi=100):
    return max(lo, min(hi, v))


class Navigator:
    def __init__(self):
        self.phase = None       # None, "reverse" or "turn"
        self.phase_end = 0.0
        self.turn_dir = 1       # 1 = turn right, -1 = turn left

    def reset(self):
        self.phase = None

    def step(self, dist, cam=None):
        """Returns (left_speed, right_speed, reason_text)."""
        now = time.time()
        f, l, r = dist["front"], dist["left"], dist["right"]
        S, T, SL = config.DRIVE_SPEED, config.TURN_SPEED, config.SLOW_SPEED

        # 1. escape move in progress
        if self.phase == "reverse":
            if now < self.phase_end:
                return -SL, -SL, "escape: reversing"
            self.phase, self.phase_end = "turn", now + 0.6
        if self.phase == "turn":
            if now < self.phase_end:
                return (T, -T, "escape: turning right") if self.turn_dir > 0 \
                    else (-T, T, "escape: turning left")
            self.phase = None

        # 2. something very close in front
        if f < config.STOP_DIST:
            self.turn_dir = 1 if r > l else -1
            self.phase, self.phase_end = "reverse", now + 0.5
            return -SL, -SL, "obstacle %.0f cm - backing up" % f

        # 3. something ahead (LiDAR) or big object (camera)
        cam_blocked = bool(cam and cam.blocked)
        if f < config.SLOW_DIST or cam_blocked:
            if cam_blocked and cam.block_side:
                go_right = cam.block_side == "left"   # object on left -> go right
            else:
                go_right = r >= l
            why = "camera sees object" if cam_blocked else "obstacle %.0f cm" % f
            if go_right:
                return SL, -SL // 3, why + " - steering right"
            return -SL // 3, SL, why + " - steering left"

        # 4. too close to a side
        if l < config.SIDE_DIST:
            return S, S // 2, "wall on left - veer right"
        if r < config.SIDE_DIST:
            return S // 2, S, "wall on right - veer left"

        # 5. clear road
        return S, S, "path clear - forward"


class AToB:
    """Drive forward to point B (the object in front) and stop there.

    Call start(d) once, then step(d) 20 times a second.
    step() returns (left, right, why). When it is finished, self.done is True
    and self.result holds a one-line summary.
    """

    def __init__(self):
        self.done = False
        self.result = ""
        self.ended_because = ""
        self.t0 = 0.0
        self.start_front = 0.0
        self.run_seconds = 0.0

    def start(self, d):
        self.done = False
        self.result = ""
        self.ended_because = ""
        self.t0 = time.time()
        self.start_front = d["front"]
        self.run_seconds = 0.0

    def step(self, d, stop_cm=None, max_time=None):
        stop_cm = config.A2B_STOP_CM if stop_cm is None else stop_cm
        max_time = config.A2B_MAX_TIME if max_time is None else max_time
        t = time.time() - self.t0
        f, l, r = d["front"], d["left"], d["right"]
        delay = config.A2B_START_DELAY
        if t < delay:
            return 0, 0, "A to B: starting in %d s (front %.0f cm)" % (delay - t + 0.99, f)
        run = t - delay
        self.run_seconds = run
        end = None
        if f <= stop_cm:
            end = "reached B"
        elif run > max_time:
            end = "time limit"
        if end:
            self.done = True
            self.ended_because = end
            self.result = ("A to B finished (%s): %.1f s, front %.0f cm to %.0f cm, about %.0f cm driven"
                           % (end, run, self.start_front, f, max(0.0, self.start_front - f)))
            return 0, 0, self.result
        speed = config.SLOW_SPEED if f < config.A2B_SLOW_CM else config.DRIVE_SPEED
        return self._centred(speed, l, r) + ("A to B: driving, front %.0f cm" % f,)

    @staticmethod
    def _centred(speed, l, r):
        """left/right wheel speeds that keep the car in the middle of two walls"""
        steer = 0
        if l < config.A2B_SIDE_LIMIT and r < config.A2B_SIDE_LIMIT:
            steer = clamp((r - l) * config.A2B_STEER_GAIN,
                          -config.A2B_MAX_STEER, config.A2B_MAX_STEER)
        return speed + steer, speed - steer

    def drive_back(self, d, seconds_left, stop_cm=None):
        """Used by DELIVERY: drive straight for a set time, stop early if blocked."""
        stop_cm = config.STOP_DIST if stop_cm is None else stop_cm
        if d["front"] <= stop_cm:
            return 0, 0, "Returning: something in front (%.0f cm) - stopped" % d["front"], True
        l, r = self._centred(config.DRIVE_SPEED, d["left"], d["right"])
        return l, r, "Returning: %.0f s left" % max(0, seconds_left), False
