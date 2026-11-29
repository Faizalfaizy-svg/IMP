# =====================================================================
#  a_to_b.py  -  drive from point A to point B using only the LiDAR.
#
#  Point A = where you put the car.
#  Point B = the object in front of it (for example the box).
#  The car waits 3 s, drives forward, keeps itself in the middle between
#  the walls, slows down when B is close and stops at A2B_STOP_CM from B.
#  (All numbers are in config.py, they start with A2B_)
#
#  Run it:   python3 a_to_b.py
#  Stop main.py first (the LiDAR and the motors can only be used by
#  one program at a time).
#  You can do the same from the web page with the "A to B" button.
# =====================================================================
import time

import config
import gpio
from lidar import Lidar
from motors import Motors
from navigation import AToB

if __name__ == "__main__":
    m = Motors()
    lid = Lidar()
    lid.start()
    try:
        print("Waiting for LiDAR...")
        t_wait = time.time()
        while not lid.ok() and time.time() - t_wait < 5:
            time.sleep(0.1)
        if not lid.ok():
            raise SystemExit("LiDAR is not giving data. Check the USB cable.")

        leg = AToB()
        leg.start(dict(lid.distances))
        print("Starting in %d s. Step away from the car." % config.A2B_START_DELAY)
        t_print = 0
        while not leg.done:
            if not lid.ok():
                print("LiDAR lost - stopping")
                break
            d = dict(lid.distances)
            l, r, why = leg.step(d)
            m.drive(l, r)
            if time.time() - t_print > 0.5:
                t_print = time.time()
                print("L %4d  R %4d   front %5.0f  left %5.0f  right %5.0f   %s"
                      % (l, r, d["front"], d["left"], d["right"], why))
            time.sleep(1.0 / config.LOOP_HZ)
        m.stop()
        print("\n=========== RESULT ===========")
        print(leg.result or "stopped early")
    except KeyboardInterrupt:
        pass
    finally:
        m.stop()
        lid.stop()
        gpio.close()
