# =====================================================================
#  calibrate.py  -  measure how far / how much your car moves in 1 second.
#  The map delivery needs these two numbers (ROUTE_CM_PER_SEC and
#  ROUTE_DEG_PER_SEC in config.py).  This program writes them for you.
#
#  You need: a tape measure, and a pen / tape to mark the floor.
#  Stop main.py first.     Run:   python3 calibrate.py
#  Do it on the SAME floor (cardboard) and with the SAME battery
#  charge as the delivery test.
# =====================================================================
import os
import re
import time

import config
import gpio
from motors import Motors

HERE = os.path.dirname(os.path.abspath(__file__))
DRIVE_SECONDS = 3.0
SPIN_SECONDS = 1.0


def ask_number(text, low, high):
    while True:
        try:
            v = float(input(text).strip())
        except ValueError:
            print("  Please type a number, for example 55")
            continue
        if low <= v <= high:
            return v
        print("  That does not look right (expected %g to %g). Try again." % (low, high))


def run(m, left, right, seconds):
    m.drive(left, right)
    time.sleep(seconds)
    m.stop()
    time.sleep(0.5)


def set_value(text, name, value):
    new, n = re.subn(r"(?m)^%s\s*=\s*[-0-9.]+" % name, "%s = %s" % (name, value), text)
    if n != 1:
        raise SystemExit("could not find %s in config.py" % name)
    return new


if __name__ == "__main__":
    m = Motors()
    try:
        print("===== PART 1 of 2 : driving straight =====")
        print("Put the car at a mark on the floor, facing forward, with 1 metre free in front.")
        print("Put a piece of tape at the FRONT of one wheel so you can measure.")
        input("Press ENTER - the car will drive for %d seconds ..." % DRIVE_SECONDS)
        run(m, config.DRIVE_SPEED + config.ROUTE_TRIM, config.DRIVE_SPEED - config.ROUTE_TRIM, DRIVE_SECONDS)
        cm = ask_number("How many cm did the car move forward?  ", 3, 300)
        cm_per_sec = round(cm / DRIVE_SECONDS, 1)
        print("  -> %.1f cm per second" % cm_per_sec)
        side = input("Did it drift to one side?  l = left, r = right, n = no:  ").strip().lower()

        print("\n===== PART 2 of 2 : spinning on the spot =====")
        print("Put a piece of tape on the floor in front of the car (a line the car points at).")
        input("Press ENTER - the car will spin RIGHT for %.0f second ..." % SPIN_SECONDS)
        run(m, config.TURN_SPEED, -config.TURN_SPEED, SPIN_SECONDS)
        print("How far did it turn? A quarter turn = 90, half turn = 180, full circle = 360.")
        deg = ask_number("How many degrees did it turn to the RIGHT?  ", 5, 1080)
        deg_per_sec = round(deg / SPIN_SECONDS, 1)
        print("  -> %.1f degrees per second" % deg_per_sec)
    finally:
        m.stop()
        m.close()
        gpio.close()

    path = os.path.join(HERE, "config.py")
    text = open(path).read()
    text = set_value(text, "ROUTE_CM_PER_SEC", cm_per_sec)
    text = set_value(text, "ROUTE_DEG_PER_SEC", deg_per_sec)
    if side in ("l", "r"):
        trim = max(0, config.ROUTE_TRIM) + 3 if side == "l" else min(0, config.ROUTE_TRIM) - 3
        text = set_value(text, "ROUTE_TRIM", trim)
        print("It drifted, so ROUTE_TRIM is now %d. Run this program again to check." % trim)
    open(path, "w").write(text)
    print("\nSaved in config.py:  ROUTE_CM_PER_SEC = %s   ROUTE_DEG_PER_SEC = %s" % (cm_per_sec, deg_per_sec))
    print("Run it a second time and check the numbers are about the same.")
