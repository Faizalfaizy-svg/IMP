# =====================================================================
#  lidar_check.py  -  makes sure the LiDAR's "front" is the CAR's front.
#
#  If the LiDAR is mounted turned round, the car looks for obstacles
#  BEHIND it while it drives forward, and it hits things. This program
#  finds the right LIDAR_ANGLE_OFFSET and LIDAR_FLIPPED and saves them
#  in config.py.
#
#  You need a box (or your feet). Stop main.py first.
#  Run:   python3 lidar_check.py
# =====================================================================
import os
import re
import time

import config

config.LIDAR_ANGLE_OFFSET = 0          # measure the RAW angles
config.LIDAR_FLIPPED = False
from lidar import Lidar

HERE = os.path.dirname(os.path.abspath(__file__))


def grab(lid, seconds=2.0):
    """average scan over a few seconds: list of 360 distances (cm, 0 = none)"""
    sums, counts = [0.0] * 360, [0] * 360
    t0 = time.time()
    while time.time() - t0 < seconds:
        for a, r in enumerate(list(lid.bins)):
            if r >= config.LIDAR_MIN_CM:
                sums[a] += r
                counts[a] += 1
        time.sleep(0.1)
    return [sums[a] / counts[a] if counts[a] else 0.0 for a in range(360)]


def new_object(before, after):
    """the angle where something NEW and close appeared (the box)"""
    best, best_a = 0.0, None
    for a in range(360):
        r1 = after[a]
        if not r1 or r1 > 120:
            continue
        r0 = before[a] or 1200.0
        drop = r0 - r1
        if drop > best:
            best, best_a = drop, a
    if best_a is None or best < 15:
        return None
    # middle of the box: all neighbouring angles that also dropped
    angs = [best_a]
    for step in (1, -1):
        a = best_a
        while True:
            a = (a + step) % 360
            r1, r0 = after[a], before[a] or 1200.0
            if r1 and r1 <= 120 and r0 - r1 > 15 and len(angs) < 90:
                angs.append(a)
            else:
                break
    # circular average
    import math
    x = sum(math.cos(math.radians(v)) for v in angs)
    y = sum(math.sin(math.radians(v)) for v in angs)
    return math.degrees(math.atan2(y, x)) % 360


def ask_place(lid, before, text):
    while True:
        input(text + "\nPress ENTER when the box is there, then step back ...")
        after = grab(lid)
        a = new_object(before, after)
        if a is not None:
            return a
        print("  I could not see the box. Put it 30-60 cm from the LiDAR, at the LiDAR's height, and try again.\n")


if __name__ == "__main__":
    lid = Lidar()
    lid.start()
    time.sleep(2)
    try:
        print("===== STEP 1 of 3 =====")
        input("Take everything away from the car (nothing closer than 1 m). Step back.\nPress ENTER ...")
        before = grab(lid)
        print("\n===== STEP 2 of 3 =====")
        front = ask_place(lid, before, "Put the box straight in FRONT of the car (the side W drives to), about 40 cm from the LiDAR.")
        print("  box seen at raw angle %.0f deg" % front)
        print("\n===== STEP 3 of 3 =====")
        input("Take the box away. Press ENTER ...")
        before = grab(lid)
        right = ask_place(lid, before, "Put the box on the car's RIGHT side, about 40 cm from the LiDAR.")
        print("  box seen at raw angle %.0f deg" % right)
    finally:
        lid.stop()

    diff = (right - front) % 360
    flipped = diff > 180                      # right side should be +90 (clockwise)
    if flipped:
        offset = int(round(front)) % 360      # -raw + offset = 0  at the front
    else:
        offset = int(round(-front)) % 360     #  raw + offset = 0  at the front
    print("\nResult:  LIDAR_ANGLE_OFFSET = %d   LIDAR_FLIPPED = %s" % (offset, flipped))
    if not (60 < diff < 120 or 240 < diff < 300):
        print("Warning: front and right were %.0f deg apart (should be about 90). Run it again." % diff)
    path = os.path.join(HERE, "config.py")
    text = open(path).read()
    text = re.sub(r"(?m)^LIDAR_ANGLE_OFFSET\s*=\s*-?\d+", "LIDAR_ANGLE_OFFSET = %d" % offset, text)
    text = re.sub(r"(?m)^LIDAR_FLIPPED\s*=\s*(True|False)", "LIDAR_FLIPPED = %s" % flipped, text)
    open(path, "w").write(text)
    print("Saved in config.py. Now run main.py: put your hand in front of the car - 'Front' must go down.")
