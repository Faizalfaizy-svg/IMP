# =====================================================================
#  route.py  -  go to a point you tap on the map, and AVOID obstacles.
#
#  x = cm to the RIGHT of point A,   y = cm in FRONT of point A.
#  Point A = where the car stood at the start, facing forward.
#
#  Where is the car?  There is no GPS and no wheel sensor, so main.py
#  works it out from the wheel commands and the two calibration numbers
#  (ROUTE_CM_PER_SEC, ROUTE_DEG_PER_SEC - run  python3 calibrate.py).
#  This file only DECIDES what to do:  Route.step(pose, d, scan)
#
#  What it does:
#    aim        spin on the spot until the car points at B
#    go         drive straight at B
#    (obstacle in the way = something inside the "corridor" in front of
#     the car, as wide as the car)
#    avoid      spin towards the side with more room until the way is clear
#    sidestep   drive forward a little to get past it, then aim at B again
#    reverse    only if there is no room to spin: back up a little
#  The car's size (CAR_FRONT_CM, CAR_BACK_CM, CAR_HALF_WIDTH_CM) is in config.py.
# =====================================================================
import math
import time

import config

INF = 1e9
_SIN = [math.sin(math.radians(a)) for a in range(360)]
_COS = [math.cos(math.radians(a)) for a in range(360)]


def wrap(deg):
    """angle in the range -180 .. 180"""
    deg = (deg + 180.0) % 360.0 - 180.0
    return 180.0 if deg == -180.0 else deg


def plan(x, y):
    """distance (cm) and bearing (deg, + = right) from A to the point (x, y)"""
    return math.hypot(x, y), math.degrees(math.atan2(x, y))


# ---------------------------------------------------------------------
#  What does the LiDAR see around the car's body?
#  The car turns on the spot around its MIDDLE (the "pivot"), which is not
#  where the LiDAR is.  All positions below are measured from the pivot:
#  fwd = straight ahead,  side = to the right.  The body is a rectangle
#  half_len() long and half_w() wide each way.
# ---------------------------------------------------------------------
def pivot_offset():
    """how far the car's middle is IN FRONT of the LiDAR centre (cm)"""
    return (config.CAR_FRONT_CM - config.CAR_BACK_CM) / 2.0


def half_len():
    return (config.CAR_FRONT_CM + config.CAR_BACK_CM) / 2.0


def points(scan):
    """[(fwd_cm, side_cm, distance_cm)] from the pivot, for every reading that is an obstacle"""
    out = []
    if not scan:
        return out
    piv, hl, hw = pivot_offset(), half_len(), config.CAR_HALF_WIDTH_CM
    for a in range(360):
        r = scan[a]
        if r < config.LIDAR_MIN_CM:
            continue
        # a single stray reading (no neighbour at a similar distance) is noise, not an obstacle
        n1, n2 = scan[a - 1], scan[(a + 1) % 360]
        if abs(n1 - r) > 10 and abs(n2 - r) > 10:
            continue
        f, s = r * _COS[a] - piv, r * _SIN[a]
        if abs(f) <= hl and abs(s) < hw:      # inside the car's own body = the car itself
            continue
        out.append((f, s, r))
    return out


def nose_hit(pts):
    """(free distance between the FRONT of the car and the nearest thing in its way, that thing's dot)"""
    hl = half_len()
    half = config.CAR_HALF_WIDTH_CM + config.ROUTE_SIDE_MARGIN_CM
    best, dot = INF, None
    for f, s, r in pts:
        if f > hl and abs(s) < half and f - hl < best:       # only what is AHEAD of the nose
            best, dot = f - hl, (f, s, r)
    return best, dot


def nose_gap(pts, d=None):
    """free distance (cm) between the FRONT of the car and the nearest thing in its way"""
    if pts is None:
        return max(0.0, d["front"]) if d else INF
    return max(0.0, nose_hit(pts)[0])


def side_gaps(pts):
    """(left_cm, right_cm): free space beside the car (from the car's side, 0 = touching)"""
    hl, hw = half_len(), config.CAR_HALF_WIDTH_CM
    left = right = INF
    for f, s, r in pts or []:
        if -hl < f < hl + 40:
            if s < 0:
                left = min(left, -s - hw)
            else:
                right = min(right, s - hw)
    return max(0.0, left), max(0.0, right)


def tail_gap(pts):
    """free distance behind the car"""
    hl = half_len()
    half = config.CAR_HALF_WIDTH_CM + config.ROUTE_SIDE_MARGIN_CM
    best = INF
    for f, s, r in pts or []:
        if f < -hl and abs(s) < half:
            best = min(best, -f - hl)
    return max(0.0, best)


def spin_room(pts, err=360.0, step=8.0, extra=0.0):
    """True if the car can turn on the spot by err degrees (+ = right) without touching anything.
    The car's body is turned a little at a time and checked against every LiDAR dot."""
    if not pts:
        return True
    hl = half_len() + 1.0 + extra             # turning on the spot: 1 cm spare is enough
    hw = config.CAR_HALF_WIDTH_CM + 1.0 + extra
    n = max(1, int(math.ceil(abs(err) / step)))
    sign = 1 if err >= 0 else -1
    for k in range(1, n + 1):
        th = math.radians(sign * min(abs(err), k * step))
        sn, cs = math.sin(th), math.cos(th)
        for f, s, r in pts:
            if abs(s * sn + f * cs) <= hl and abs(s * cs - f * sn) <= hw:
                return False
    return True


def pass_side(pts):
    """which way round the obstacle ahead is shorter?  +1 = pass on the right, -1 = on the left.
    Looks at the dots just ahead of the car and finds how far the obstacle reaches to each side."""
    hl = half_len()
    zone = config.CAR_HALF_WIDTH_CM + config.ROUTE_SIDE_MARGIN_CM
    near = sorted(s for f, s, r in (pts or []) if hl < f < hl + 90 and abs(s) < 160)
    if not near:
        return 1
    centre = [v for v in near if abs(v) < zone]
    if not centre:
        return 1
    left, right = min(centre), max(centre)
    for v in reversed([v for v in near if v < left]):        # grow the obstacle outwards while dots are joined
        if left - v <= 15:
            left = v
        else:
            break
    for v in [v for v in near if v > right]:
        if v - right <= 15:
            right = v
        else:
            break
    return 1 if right <= -left else -1       # the shorter reach wins


class Route:
    """Call step(pose, d, scan) about 20 times a second.
    pose = (x_cm, y_cm, heading_deg)   d = {"front","left","right"} (cm from the car's edge)
    scan = list of 360 distances in cm (0 = nothing) or None.
    Returns (left, right, why, finished).  If it gives up, self.failed says why."""

    def __init__(self, tx, ty, final_heading=None, start_delay=0.0, label="route"):
        self.fx, self.fy = tx, ty            # the real goal
        self.tx, self.ty = tx, ty            # where we are heading right now (a waypoint on the way)
        self.path_obj = None
        self.wps = []
        self.wp_i = 0
        self.final_heading = final_heading
        self.start_delay = start_delay
        self.label = label
        self.t0 = None
        self.state = "aim"
        self.failed = ""
        self.finished = False
        self.avoids = 0
        self.avoid_dir = 1
        self.mark = None          # pose where a sidestep / reverse / avoid spin began
        self.wait_t = None
        self.after_reverse = "aim"
        self.tick = 0
        self.flips = 0
        self.tried_other = False
        self.backups = 0
        self.chunk = 0.0
        self.pause_until = 0.0
        self.last_sign = 0

    # ----- builders -----
    @classmethod
    def outbound(cls, x, y):
        return cls(x, y, None, start_delay=config.A2B_START_DELAY, label="going to B")

    @classmethod
    def back(cls, home=(0.0, 0.0, 0.0)):
        return cls(home[0], home[1], home[2], label="coming back")

    # ----- helpers -----
    def _tol_deg(self):
        return max(config.ROUTE_TURN_TOL_DEG, 0.5 * config.ROUTE_DEG_PER_SEC / config.LOOP_HZ)

    def _spin(self, sign):
        return sign * config.TURN_SPEED, -sign * config.TURN_SPEED

    def _go(self):
        t = config.ROUTE_TRIM
        return config.DRIVE_SPEED + t, config.DRIVE_SPEED - t

    def _fail(self, why):
        self.failed = why
        return 0, 0, why, False

    # ----- 20x per second -----
    def step(self, pose, d, scan, now, path=None):
        x, y, h = pose
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 < self.start_delay:
            return 0, 0, "%s: starting in %d s - step away" % (
                self.label, self.start_delay - (now - self.t0) + 0.99), False

        pts = points(scan) if scan else None
        gap = nose_gap(pts, d)

        # --- follow the planned path (a list of waypoints made from the map) ---
        if path is not self.path_obj:
            self.path_obj = path
            self.wps = list(path) if path else []
            self.wp_i = 0
        while self.wps and self.wp_i < len(self.wps) - 1 and \
                math.hypot(self.wps[self.wp_i][0] - x, self.wps[self.wp_i][1] - y) < config.ROUTE_WAYPOINT_CM:
            self.wp_i += 1
        final_leg = (not self.wps) or self.wp_i == len(self.wps) - 1
        self.tx, self.ty = self.wps[self.wp_i] if self.wps else (self.fx, self.fy)

        dx, dy = self.tx - x, self.ty - y
        dist = math.hypot(dx, dy)
        bearing = math.degrees(math.atan2(dx, dy))
        dist_goal = math.hypot(self.fx - x, self.fy - y)
        arrived = final_leg and dist <= config.ROUTE_ARRIVE_CM
        tol = self._tol_deg()
        # very close to the end and it is beside / behind the car: do NOT turn round for a few cm
        if final_leg and not arrived and dist <= config.ROUTE_NEAR_CM and self.state in ("aim", "go") \
                and abs(wrap(bearing - h)) > 50:
            arrived = True

        # --- close enough to B, but something is standing at B (a box): that is fine ---
        if (not arrived and gap < config.ROUTE_AVOID_CM and dist_goal < config.ROUTE_AVOID_CM + 30
                and self.state in ("go", "aim")):
            arrived = True

        if arrived and self.state in ("aim", "go"):
            if self.final_heading is None:
                self.finished = True
                return 0, 0, "%s: arrived" % self.label, True
            self.state = "final"

        if self.state == "final":
            err = wrap(self.final_heading - h)
            if abs(err) <= max(tol, config.ROUTE_FINAL_TOL_DEG) or self._wobbling(err):
                self.finished = True
                return 0, 0, "%s: arrived" % self.label, True
            return self._turn_safely(err, pts, "%s: turning to face forward" % self.label, pose)

        # ----------------------------------------------------------------- aim
        if self.state == "aim":
            err = wrap(bearing - h)
            if abs(err) <= tol or self._wobbling(err):
                self.flips, self.last_sign = 0, 0
                self.state = "go"
            else:
                return self._turn_safely(err, pts, "%s: turning towards B (%.0f deg to go)" % (
                    self.label, abs(err)), pose)

        # ------------------------------------------------------------------ go
        if self.state == "go":
            err = wrap(bearing - h)
            reaim = config.ROUTE_REAIM_DEG if dist > config.ROUTE_NEAR_CM else 50
            if abs(err) > reaim:
                self.state = "aim"
                return 0, 0, "%s: re-aiming" % self.label, False
            if gap < config.ROUTE_AVOID_CM:
                self.avoids += 1
                if self.avoids > config.ROUTE_MAX_AVOIDS:
                    return self._fail("could not find a way round the obstacle - gave up")
                self.avoid_dir = pass_side(pts)                  # go round the shorter way
                self.tried_other = False
                self.mark = pose
                if pts is not None and tail_gap(pts) >= 8:
                    self.after_reverse = "avoid"               # first back away from it, then turn
                    self.state = "reverse"
                    return 0, 0, "%s: obstacle %.0f cm ahead - backing up" % (self.label, gap), False
                self.state = "avoid"
            else:
                l, r = self._go()
                return l, r, "%s: driving, %.0f cm to go (gap ahead %s)" % (
                    self.label, dist_goal, "clear" if gap >= INF else "%.0f cm" % gap), False

        # ------------------------------------------------------ avoid: spin away
        if self.state == "avoid":
            turned = self.avoid_dir * wrap(h - self.mark[2])
            if turned < -30:
                turned += 360                    # turned more than half a circle
            if gap >= config.ROUTE_AVOID_CM + 30:
                self.mark = pose
                self.state = "sidestep"
            elif turned > (240 if self.tried_other else 120):
                if self.tried_other:
                    return self._fail("no way round the obstacle - gave up")
                self.tried_other = True                         # try the other side
                self.avoid_dir = -self.avoid_dir
                self.mark = pose
                self.after_reverse = "avoid"
                self.state = "reverse"
                return 0, 0, "%s: no way on this side - backing up, trying the other side" % self.label, False
            else:
                return self._turn_safely(self.avoid_dir * 60, pts,
                                         "%s: obstacle %.0f cm ahead - turning %s" % (
                                             self.label, gap, "right" if self.avoid_dir > 0 else "left"), pose)

        # -------------------------------------------------------- sidestep: get past
        # drive on past the obstacle, and turn back towards B a little at a time
        # whenever there is room (never turn into the obstacle)
        if self.state == "sidestep":
            went = math.hypot(x - self.mark[0], y - self.mark[1])
            err = wrap(bearing - h)
            if went >= config.ROUTE_SIDESTEP_CM and abs(err) <= tol:
                self.state = "go"
                return 0, 0, "%s: past it - heading for B" % self.label, False
            if gap < config.ROUTE_AVOID_CM:
                self.state = "go"                     # still something ahead: go round again
                return 0, 0, "%s: still something ahead" % self.label, False
            if went >= config.ROUTE_SIDESTEP_CM and abs(err) > tol:
                one = max(-12.0, min(12.0, err))
                if spin_room(pts, one, extra=4.0):
                    l, r = self._spin(1 if err > 0 else -1)
                    return l, r, "%s: past it - turning back towards B" % self.label, False
            l, r = self._go()
            return l, r, "%s: going past the obstacle" % self.label, False

        # ------------------------------------------------------ reverse: make room
        if self.state == "reverse":
            went = math.hypot(x - self.mark[0], y - self.mark[1])
            if went >= config.ROUTE_BACKUP_CM or tail_gap(pts) < 5:
                self.state = self.after_reverse
                return 0, 0, "%s: backed up" % self.label, False
            return -config.DRIVE_SPEED, -config.DRIVE_SPEED, "%s: backing up to make room" % self.label, False

        return 0, 0, "%s: idle" % self.label, False

    def _turn_safely(self, err, pts, why, pose):
        """spin towards err (deg, + = right) - but only if the car will not touch anything"""
        if config.ROUTE_SPIN_CHECK and not spin_room(pts, err):
            # no room to turn this way: maybe the other way round (the long way) is free
            other = err - 360.0 if err > 0 else err + 360.0
            if spin_room(pts, other):
                err = other
            elif tail_gap(pts) >= 15 and self.state != "reverse" and self.backups < 2:
                self.backups += 1
                self.after_reverse = self.state
                self.mark = pose
                self.state = "reverse"
                return 0, 0, "%s: no room to turn - backing up" % self.label, False
            else:
                return self._no_room()
        self.wait_t = None
        self.backups = 0
        now = time.time()
        if now < self.pause_until:
            return 0, 0, why + " (checking direction)", False
        if abs(err) > config.ROUTE_SLOW_TURN_DEG:
            self.chunk += config.ROUTE_DEG_PER_SEC / float(config.LOOP_HZ)
            if self.chunk >= config.ROUTE_TURN_CHUNK_DEG:          # a big turn: stop for a moment, let the LiDAR check
                self.chunk = 0.0
                self.pause_until = now + config.ROUTE_TURN_PAUSE
        self.tick += 1
        # last part of a turn: short pushes with pauses, so the car does not overshoot
        if abs(err) < config.ROUTE_SLOW_TURN_DEG and self.tick % 3:
            return 0, 0, why, False
        l, r = self._spin(1 if err > 0 else -1)
        return l, r, why, False

    def _no_room(self):
        if True:
            if self.wait_t is None:
                self.wait_t = 0
            self.wait_t += 1.0 / config.LOOP_HZ
            if self.wait_t > config.ROUTE_BLOCK_WAIT:
                return self._fail("no room to turn - move the car away from the walls")
            return 0, 0, "%s: no room to turn - waiting" % self.label, False

    def _wobbling(self, err):
        """the car keeps overshooting left / right: good enough, stop turning"""
        sign = 1 if err > 0 else -1
        if self.last_sign and sign != self.last_sign:
            self.flips += 1
        self.last_sign = sign
        if self.flips >= 3:
            self.flips, self.last_sign = 0, 0
            return True
        return False
