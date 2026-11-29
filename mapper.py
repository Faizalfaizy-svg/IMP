# =====================================================================
#  mapper.py  -  builds a REAL MAP of the room from the LiDAR, and plans
#                a path across it.
#
#  GridMap   an "occupancy grid": the floor is cut into 5 cm squares.
#            Every LiDAR scan marks the squares the beam passed through as
#            FREE and the square where it stopped as OCCUPIED (a wall, a box).
#            It also corrects the car's estimated position by lining each
#            new scan up with the map (so the position does not drift).
#  plan()    finds a path from the car to point B that keeps away from
#            walls and boxes (A* search).
#
#  All positions are in cm, measured from point A:  x = right, y = forward.
# =====================================================================
import heapq
import math
import threading

import numpy as np

import config

_A = np.arange(360)
_COS = np.cos(np.radians(_A))
_SIN = np.sin(np.radians(_A))

FREE_STEP = 0.45      # how much one beam passing makes a square "more free"
OCC_STEP = 1.20       # how much one beam stopping makes a square "more occupied"
L_MIN, L_MAX = -3.0, 6.0
OCC_AT = 2.0          # log-odds above this = occupied (needs 2 or more hits: stray dots are ignored)
FREE_AT = -0.15       # log-odds below this = free


def pivot_offset():
    return (config.CAR_FRONT_CM - config.CAR_BACK_CM) / 2.0


def half_len():
    return (config.CAR_FRONT_CM + config.CAR_BACK_CM) / 2.0


class GridMap:
    def __init__(self):
        self.res = float(config.MAP_RES_CM)
        self.n = int(config.MAP_SIZE_CM / self.res)
        self.x0 = self.y0 = -config.MAP_SIZE_CM / 2.0
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.L = np.zeros((self.n, self.n), np.float32)
            self.updates = 0

    # ---------- geometry ----------
    def _hits(self, pose, scan):
        """world coordinates of every LiDAR reading that is not the car itself.
        returns (wx, wy, lx, ly, r, idx) - idx = which degree each reading came from"""
        x, y, h = pose
        hr = math.radians(h)
        lx = x - pivot_offset() * math.sin(hr)          # the LiDAR sits behind the car's middle
        ly = y - pivot_offset() * math.cos(hr)
        r = np.asarray(scan, np.float32)
        f = r * _COS - pivot_offset()
        s = r * _SIN
        body = (np.abs(f) <= half_len()) & (np.abs(s) < config.CAR_HALF_WIDTH_CM)
        ok = (r >= config.LIDAR_MIN_CM) & (r <= config.MAP_MAX_RANGE_CM) & ~body
        idx = _A[ok]
        rr = r[ok]
        ang = np.radians(idx + h)
        return lx + rr * np.sin(ang), ly + rr * np.cos(ang), lx, ly, rr, idx

    # ---------- build the map ----------
    def update(self, pose, scan):
        wx, wy, lx, ly, rr, idx = self._hits(pose, scan)
        if len(rr) < 20:
            return
        n = self.n
        with self.lock:
            # 1. beams passing through = free
            step = self.res * 0.8
            k = np.arange(1, int(config.MAP_MAX_RANGE_CM / step) + 1, dtype=np.float32) * step
            t = k[None, :]
            ok = t < (rr[:, None] - self.res)
            ang = np.radians(idx + pose[2])
            px = lx + t * np.sin(ang)[:, None]
            py = ly + t * np.cos(ang)[:, None]
            iy2 = np.floor((py[ok] - self.y0) / self.res).astype(int)
            ix2 = np.floor((px[ok] - self.x0) / self.res).astype(int)
            good = (iy2 >= 0) & (iy2 < n) & (ix2 >= 0) & (ix2 < n)
            flat = np.unique(iy2[good] * n + ix2[good])
            Lf = self.L.reshape(-1)
            Lf[flat] = np.maximum(Lf[flat] - FREE_STEP, L_MIN)

            # 2. where the beam stopped = occupied. Also fill the gap between neighbouring hits
            #    so that walls have no holes.
            ox, oy = [wx], [wy]
            adj = (idx[1:] - idx[:-1] == 1) & (np.abs(rr[1:] - rr[:-1]) < np.maximum(8.0, 0.08 * rr[:-1]))
            if adj.any():
                ax_, ay_ = wx[:-1][adj], wy[:-1][adj]
                bx_, by_ = wx[1:][adj], wy[1:][adj]
                for q in (0.25, 0.5, 0.75):
                    ox.append(ax_ + (bx_ - ax_) * q)
                    oy.append(ay_ + (by_ - ay_) * q)
            ox, oy = np.concatenate(ox), np.concatenate(oy)
            iy3 = np.floor((oy - self.y0) / self.res).astype(int)
            ix3 = np.floor((ox - self.x0) / self.res).astype(int)
            good = (iy3 >= 0) & (iy3 < n) & (ix3 >= 0) & (ix3 < n)
            flat = np.unique(iy3[good] * n + ix3[good])
            Lf[flat] = np.minimum(Lf[flat] + OCC_STEP, L_MAX)
            self.updates += 1

    # ---------- keep the position right ----------
    def _field(self):
        """'how close to a wall' picture of the map: 1 on a wall, fading to 0 about 10 cm away"""
        with self.lock:
            occ = (self.L >= OCC_AT).astype(np.float32)
            known = np.abs(self.L) > 0.05
        field = occ.copy()
        for dy in (-2, -1, 0, 1, 2):
            for dx in (-2, -1, 0, 1, 2):
                if dx or dy:
                    w = math.exp(-((dx * dx + dy * dy) * self.res * self.res) / (2 * 5.0 ** 2))
                    np.maximum(field, np.roll(np.roll(occ, dy, 0), dx, 1) * w, out=field)
        return field, known, int(occ.sum())

    def match(self, pose, scan, wide=False, huge=False):
        """Line the scan up with the map.  Returns (best_pose, quality 0..1).
        quality = how much of the scan lies on walls already in the map (0.5+ = a good fit).
        wide = search further (after a turn, when the heading may be well off)."""
        field, known, nocc = self._field()
        if nocc < 40:
            return pose, -1.0                      # map too new to compare with
        r = np.asarray(scan, np.float32)
        f = r * _COS - pivot_offset()
        sd = r * _SIN
        body = (np.abs(f) <= half_len() + 3) & (np.abs(sd) < config.CAR_HALF_WIDTH_CM + 3)
        ok = (r >= config.LIDAR_MIN_CM) & (r <= config.MAP_MAX_RANGE_CM) & ~body
        if ok.sum() < 40:
            return pose, -1.0
        rr, idx = r[ok], _A[ok].astype(np.float32)
        if len(rr) > 220:
            k = np.linspace(0, len(rr) - 1, 220).astype(int)
            rr, idx = rr[k], idx[k]
        x, y, h = pose
        best = np.array([x, y, h], np.float32)

        def score(c):
            hh = np.radians(c[:, 2])
            lx = c[:, 0] - pivot_offset() * np.sin(hh)
            ly = c[:, 1] - pivot_offset() * np.cos(hh)
            ang = np.radians(idx)[None, :] + hh[:, None]
            wx = lx[:, None] + rr[None, :] * np.sin(ang)
            wy = ly[:, None] + rr[None, :] * np.cos(ang)
            ix = np.floor((wx - self.x0) / self.res).astype(int)
            iy = np.floor((wy - self.y0) / self.res).astype(int)
            good = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
            v = np.zeros(ix.shape, np.float32)
            v[good] = field[iy[good], ix[good]]
            kn = np.zeros(ix.shape, bool)
            kn[good] = known[iy[good], ix[good]]
            # rank by how many points sit on walls; quality only counts the part of the room already mapped
            return v.sum(axis=1), v.sum(axis=1) / np.maximum(kn.sum(axis=1), 1), kn.sum(axis=1)

        if huge:     # lost: look up to 60 cm and 70 degrees away
            stages = ((60.0, 10.0, 70.0, 5.0), (10.0, 3.0, 6.0, 1.5), (3.0, 1.0, 1.5, 0.5))
        elif wide:
            stages = ((30.0, 5.0, 24.0, 3.0), (6.0, 2.0, 4.0, 1.0), (2.0, 1.0, 1.0, 0.5))
        else:
            stages = ((12.0, 4.0, 8.0, 2.0), (4.0, 1.0, 2.0, 0.5))
        q = 0.0
        for span, step, rspan, rstep in stages:
            a = np.arange(-span, span + 0.01, step, dtype=np.float32)
            b = np.arange(-rspan, rspan + 0.01, rstep, dtype=np.float32)
            gx, gy, gr = np.meshgrid(a, a, b, indexing="ij")
            c = np.stack([gx.ravel() + best[0], gy.ravel() + best[1], gr.ravel() + best[2]], axis=1)
            tot, qual, nk = score(c)
            # prefer the answer closest to where the wheels say we are: along a long straight
            # wall every position fits equally well, and then the wheel estimate must win
            move = np.hypot(c[:, 0] - x, c[:, 1] - y)
            turn = np.abs((c[:, 2] - h + 180.0) % 360.0 - 180.0)
            rank = tot / len(rr) - (0.001 if huge else 0.004) * move - (0.002 if huge else 0.008) * turn
            i = int(np.argmax(rank))
            best, q = c[i], float(qual[i])
            if nk[i] < 30:
                return pose, -1.0              # the scan sees almost only new places: nothing to compare
        return (float(best[0]), float(best[1]), (float(best[2]) + 180.0) % 360.0 - 180.0), q

    # ---------- for the web page ----------
    def classes(self):
        """array: 0 unknown, 1 free, 2 occupied"""
        with self.lock:
            L = self.L.copy()
        c = np.zeros(L.shape, np.uint8)
        c[L <= FREE_AT] = 1
        occ = L >= OCC_AT
        # remove lonely dots (an occupied square with no occupied neighbour = noise)
        nb = np.zeros(occ.shape, np.int16)
        o = occ.astype(np.int16)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dy or dx:
                    nb += np.roll(np.roll(o, dy, 0), dx, 1)
        occ &= nb >= 1
        c[occ] = 2
        return c

    def crop(self):
        """the part of the map that is known, for the web page"""
        c = self.classes()
        known = np.argwhere(c > 0)
        if len(known) == 0:
            return None
        (y_lo, x_lo), (y_hi, x_hi) = known.min(axis=0), known.max(axis=0)
        sub = np.ascontiguousarray(c[y_lo:y_hi + 1, x_lo:x_hi + 1])
        return {"res": self.res, "x": self.x0 + x_lo * self.res, "y": self.y0 + y_lo * self.res,
                "w": int(sub.shape[1]), "h": int(sub.shape[0]), "data": sub.tobytes()}

    def occupied_count(self):
        with self.lock:
            return int((self.L >= OCC_AT).sum())


# =====================================================================
#  Path planning (A*)
# =====================================================================
PLAN_RES = 10.0   # cm - planning squares (coarser than the map: faster)


def _coarse(gm):
    """(occupied, unknown) on the 10 cm planning grid"""
    c = gm.classes()
    f = int(round(PLAN_RES / gm.res))
    n = (c.shape[0] // f) * f
    c = c[:n, :n].reshape(n // f, f, n // f, f)
    occ = (c == 2).any(axis=(1, 3))
    unk = ~((c == 1).any(axis=(1, 3)) | occ)
    return occ, unk, f


def _dilate(mask, cells):
    out = mask.copy()
    for dy in range(-cells, cells + 1):
        for dx in range(-cells, cells + 1):
            if dx * dx + dy * dy <= cells * cells and (dx or dy):
                sh = np.zeros_like(mask)
                ys = slice(max(0, dy), mask.shape[0] + min(0, dy))
                yd = slice(max(0, -dy), mask.shape[0] + min(0, -dy))
                xs = slice(max(0, dx), mask.shape[1] + min(0, dx))
                xd = slice(max(0, -dx), mask.shape[1] + min(0, -dx))
                sh[ys, xs] = mask[yd, xd]
                out |= sh
    return out


def _line_clear(blocked, a, b):
    """True if the straight line between grid cells a and b does not cross a blocked cell"""
    (y0, x0), (y1, x1) = a, b
    n = max(abs(y1 - y0), abs(x1 - x0), 1)
    for i in range(n + 1):
        y = int(round(y0 + (y1 - y0) * i / n))
        x = int(round(x0 + (x1 - x0) * i / n))
        if blocked[y, x]:
            return False
    return True


def _plan(gm, start, goal, infl_cm):
    """Find a path from start (x, y) to goal (x, y), both in cm from A.
    Returns (waypoints, error).  waypoints = [(x, y), ...] ending at the goal; error = "" if fine."""
    occ, unk, f = _coarse(gm)
    if occ.sum() < 8:
        return None, "the map is still empty - wait a moment so the LiDAR can see the area"
    cell = PLAN_RES
    ox = gm.x0
    oy = gm.y0
    n = occ.shape[0]

    def to_cell(p):
        return (int((p[1] - oy) // cell), int((p[0] - ox) // cell))

    def to_cm(c):
        return (ox + (c[1] + 0.5) * cell, oy + (c[0] + 0.5) * cell)

    s, g = to_cell(start), to_cell(goal)
    for c in (s, g):
        if not (0 <= c[0] < n and 0 <= c[1] < n):
            return None, "that point is outside the map"
    blocked = _dilate(occ, int(math.ceil(infl_cm / cell)))
    # B must be inside the area the LiDAR has seen (not far out in the dark)
    sy, sx = np.nonzero(~unk)
    if len(sy) == 0 or not (sy.min() - 3 <= g[0] <= sy.max() + 3 and sx.min() - 3 <= g[1] <= sx.max() + 3):
        return None, "B is outside the area the LiDAR can see - tap inside the white area"
    # the car may be standing close to a wall: clear a patch around it so it can drive out
    r0 = int(math.ceil(60.0 / cell))
    for dy in range(-r0, r0 + 1):
        for dx in range(-r0, r0 + 1):
            yy, xx = s[0] + dy, s[1] + dx
            if 0 <= yy < n and 0 <= xx < n and dx * dx + dy * dy <= r0 * r0 and not occ[yy, xx]:
                blocked[yy, xx] = False
    # which squares can the car reach from where it is? (flood fill)
    reach = np.zeros_like(blocked)
    stack = [s]
    reach[s] = True
    while stack:
        cy, cx = stack.pop()
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            yy, xx = cy + dy, cx + dx
            if 0 <= yy < n and 0 <= xx < n and not reach[yy, xx] and not blocked[yy, xx]:
                reach[yy, xx] = True
                stack.append((yy, xx))
    if not reach[g]:
        # B is on / too close to a wall, or closed in: use the nearest place the car CAN reach (up to 50 cm away)
        rr = int(50 / cell)
        ys2, xs2 = np.nonzero(reach[max(0, g[0] - rr):g[0] + rr + 1, max(0, g[1] - rr):g[1] + rr + 1])
        if len(ys2) == 0:
            return None, "the car cannot get to B (walls or boxes in the way) - tap another white place"
        ys2 = ys2 + max(0, g[0] - rr)
        xs2 = xs2 + max(0, g[1] - rr)
        k = int(np.argmin((ys2 - g[0]) ** 2 + (xs2 - g[1]) ** 2))
        g = (int(ys2[k]), int(xs2[k]))
        goal = to_cm(g)

    # ---- the straight line is clear? then just go straight ----
    if _line_clear(blocked, s, g):
        return [(float(goal[0]), float(goal[1]))], ""

    # ---- A* ----
    cost_unknown = 6.0          # strongly prefer floor the LiDAR has SEEN (white) over grey
    openq = [(0.0, s)]
    came, gsc = {s: None}, {s: 0.0}
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
    found = False
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == g:
            found = True
            break
        for dy, dx, w in moves:
            ny, nx = cur[0] + dy, cur[1] + dx
            if not (0 <= ny < n and 0 <= nx < n) or blocked[ny, nx]:
                continue
            if dy and dx and (blocked[cur[0] + dy, cur[1]] or blocked[cur[0], cur[1] + dx]):
                continue                                             # no cutting corners
            cst = gsc[cur] + w * (cost_unknown if unk[ny, nx] else 1.0)
            if cst < gsc.get((ny, nx), 1e18):
                gsc[(ny, nx)] = cst
                came[(ny, nx)] = cur
                h = math.hypot(g[0] - ny, g[1] - nx)
                heapq.heappush(openq, (cst + h, (ny, nx)))
    if not found:
        return None, "no clear way to B (it is blocked by walls or boxes)"
    cells = []
    c = g
    while c is not None:
        cells.append(c)
        c = came[c]
    cells.reverse()
    if len(cells) == 1:
        return [(float(goal[0]), float(goal[1]))], ""
    # make it a few straight pieces: keep a point only when the straight line would hit something
    keep = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not _line_clear(blocked, cells[i], cells[j]):
            j -= 1
        keep.append(cells[j])
        i = j
    pts = [to_cm(c) for c in keep[1:]]
    pts[-1] = (float(goal[0]), float(goal[1]))
    return pts, ""


def path_length(start, pts):
    total, p = 0.0, start
    for q in pts:
        total += math.hypot(q[0] - p[0], q[1] - p[1])
        p = q
    return total


class PathService:
    """Keeps a fresh path to the goal. The first path for a new goal is made at once,
    after that it is renewed every few seconds in the background (the map keeps growing)."""

    def __init__(self, gm):
        self.gm = gm
        self.goal = None
        self.path = None
        self.error = ""
        self.t = 0.0
        self.busy = False
        self.lock = threading.Lock()

    def prime(self, goal, path, now):
        with self.lock:
            self.goal, self.path, self.error, self.t = (round(goal[0]), round(goal[1])), path, "", now

    def get(self, goal, pose, now, every=2.0):
        key = (round(goal[0]), round(goal[1]))
        if key != self.goal:
            path, err = plan(self.gm, (pose[0], pose[1]), goal)
            with self.lock:
                self.goal, self.path, self.error, self.t = key, path, err, now
            return self.path
        if not self.busy and now - self.t > every:
            self.busy = True
            threading.Thread(target=self._run, args=(pose, goal, now), daemon=True).start()
        return self.path

    def _run(self, pose, goal, now):
        try:
            path, err = plan(self.gm, (pose[0], pose[1]), goal)
            with self.lock:
                if path:
                    self.path = path          # a new list = the route restarts from its first point
                self.error = err
                self.t = now
        finally:
            self.busy = False


# =====================================================================
#  HomeMatcher - remembers what the LiDAR saw at the START point (A).
#  On the way back the car compares the live scan with that picture and
#  works out exactly where it is compared with A, so it stops on the real
#  start spot (not where the wheel-time estimate thinks A is).
# =====================================================================
def _pivot_points(scan):
    """(right_cm, forward_cm) of every LiDAR reading, measured from the car's middle"""
    r = np.asarray(scan, np.float32)
    f = r * _COS - pivot_offset()
    s = r * _SIN
    body = (np.abs(f) <= half_len() + 3) & (np.abs(s) < config.CAR_HALF_WIDTH_CM + 3)
    ok = (r >= config.LIDAR_MIN_CM) & (r <= config.MAP_MAX_RANGE_CM) & ~body
    return s[ok], f[ok]


def rel_pose(home, pose):
    """pose of the car seen from home (x right of home, y in front of home, heading)"""
    hx, hy, hh = home
    dx, dy = pose[0] - hx, pose[1] - hy
    c, s = math.cos(math.radians(hh)), math.sin(math.radians(hh))
    return (dx * c - dy * s, dx * s + dy * c, (pose[2] - hh + 180.0) % 360.0 - 180.0)


def abs_pose(home, rel):
    """the opposite of rel_pose"""
    hx, hy, hh = home
    c, s = math.cos(math.radians(hh)), math.sin(math.radians(hh))
    return (hx + rel[0] * c + rel[1] * s, hy - rel[0] * s + rel[1] * c, (rel[2] + hh + 180.0) % 360.0 - 180.0)


class HomeMatcher:
    RES = 2.0        # cm
    SIZE = 640.0     # cm

    def __init__(self, scan):
        xs, ys = _pivot_points(scan)
        self.count = len(xs)
        n = int(self.SIZE / self.RES)
        self.n = n
        hit = np.zeros((n, n), np.float32)
        ix = np.floor((xs + self.SIZE / 2) / self.RES).astype(int)
        iy = np.floor((ys + self.SIZE / 2) / self.RES).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        hit[iy[ok], ix[ok]] = 1.0
        # blur each hit into a soft blob (score 1 on the dot, falling off over ~8 cm)
        field = np.zeros_like(hit)
        rad = 4
        for dy in range(-rad, rad + 1):
            for dx in range(-rad, rad + 1):
                w = math.exp(-((dx * dx + dy * dy) * self.RES * self.RES) / (2 * 4.0 ** 2))
                sh = np.roll(np.roll(hit, dy, 0), dx, 1) * w
                np.maximum(field, sh, out=field)
        self.field = field

    def ok(self):
        return self.count >= 40

    def _score(self, xs, ys, cand):
        th = np.radians(cand[:, 2])[:, None]
        c, s = np.cos(th), np.sin(th)
        X = cand[:, 0:1] + xs[None, :] * c + ys[None, :] * s
        Y = cand[:, 1:2] - xs[None, :] * s + ys[None, :] * c
        ix = np.floor((X + self.SIZE / 2) / self.RES).astype(int)
        iy = np.floor((Y + self.SIZE / 2) / self.RES).astype(int)
        good = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        v = np.zeros(X.shape, np.float32)
        v[good] = self.field[iy[good], ix[good]]
        return v.mean(axis=1)

    def match(self, scan, guess, xy=40.0, rot=16.0):
        """guess = the car's pose seen from home (rel_pose). Returns (better_rel_pose, score) or (None, 0)."""
        xs, ys = _pivot_points(scan)
        if len(xs) < 40:
            return None, 0.0
        if len(xs) > 200:
            k = np.linspace(0, len(xs) - 1, 200).astype(int)
            xs, ys = xs[k], ys[k]
        best = np.array(guess, np.float32)
        for span_xy, step_xy, span_r, step_r in ((xy, 4.0, rot, 2.0), (4.0, 1.0, 2.0, 0.5)):
            a = np.arange(-span_xy, span_xy + 0.01, step_xy, dtype=np.float32)
            b = np.arange(-span_r, span_r + 0.01, step_r, dtype=np.float32)
            gx, gy, gr = np.meshgrid(a, a, b, indexing="ij")
            cand = np.stack([gx.ravel() + best[0], gy.ravel() + best[1], gr.ravel() + best[2]], axis=1)
            sc = self._score(xs, ys, cand)
            i = int(np.argmax(sc))
            best, score = cand[i], float(sc[i])
        g = np.array([guess], np.float32)
        if score < 0.30 or score < float(self._score(xs, ys, g)[0]) + 0.02:
            return None, score
        return (float(best[0]), float(best[1]), float(best[2])), score


def plan(gm, start, goal):
    """Find a path from start (x, y) to goal (x, y), both in cm from A.
    Tries the normal gap from walls first; if that is impossible or makes a big detour,
    tries again with a tight gap (just the car's half width + 1 cm)."""
    normal = config.MAP_INFLATE_CM or (config.CAR_HALF_WIDTH_CM + 4)
    tight = config.CAR_HALF_WIDTH_CM + 1
    path, err = _plan(gm, start, goal, normal)
    straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
    if path and path_length(start, path) <= 1.4 * straight + 20:
        return path, ""
    p2, e2 = _plan(gm, start, goal, tight)
    if p2 and (not path or path_length(start, p2) < path_length(start, path)):
        return p2, ""
    return (path, "") if path else (None, err)


def plan_via(gm, start, points):
    """A path through YOUR points in order (the last point = B)."""
    out, cur = [], start
    for i, p in enumerate(points):
        seg, err = plan(gm, cur, p)
        if not seg:
            return None, "point %d: %s" % (i + 1, err)
        out += seg
        cur = seg[-1]
    return out, ""
