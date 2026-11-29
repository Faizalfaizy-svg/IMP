# =====================================================================
#  motors.py  -  drives the two sides of the car through the 15 A drivers.
#
#  Everything in the program calls   Motors.drive(left, right)
#      left / right = -100 (full reverse) ... +100 (full forward)
#
#  How it works (matches how YOUR car is wired):
#    * each side has 2 direction pins (one = wheels forward, one = backward).
#      They are set in config.py:
#         LEFT_FWD_PIN, LEFT_BACK_PIN, RIGHT_FWD_PIN, RIGHT_BACK_PIN
#      Only ONE of the two is ever ON (both ON would brake the wheel).
#      They are plain ON / OFF - never PWM.
#    * speed is set by the two driver PWM pins (ENA, ENB).
#      config.SPEED_MODE says how:  "common" / "per_side" / "full"
#
#    * BOTH sides the same way: on this car both drivers stop if the two forward pins
#      (or the two backward pins) are ON together. So the sides take turns very fast
#      (see _slicer) - config.SAME_DIRECTION_MODE = "slice".
#
#  Run  motor_test.py  if a wheel turns the wrong way.
#  Run THIS file on its own for a quick test of the 8 basic moves.
# =====================================================================
import threading
import time

import config
import gpio


def _clamp(v):
    return max(-100, min(100, int(v)))


def _duty(speed):
    """1..100 speed -> PWM %, scaled from MIN_DUTY so small speeds still move the car"""
    speed = abs(speed)
    if speed == 0:
        return 0.0
    return config.MIN_DUTY + (100 - config.MIN_DUTY) * speed / 100.0


class Motors:
    PERIOD = 0.01           # s - one "take turns" cycle (100 times a second)

    def __init__(self):
        self._dir_pins = (config.LEFT_FWD_PIN, config.LEFT_BACK_PIN,
                          config.RIGHT_FWD_PIN, config.RIGHT_BACK_PIN)
        for p in self._dir_pins:
            gpio.output(p, 0)
        self._full = (config.SPEED_MODE == "full")
        for p in (config.ENA, config.ENB):
            gpio.output(p, 1 if self._full else 0)
        self.left = 0           # what the CAR is told to do (shown on the web page)
        self.right = 0
        self._last = None       # last values sent to the hardware
        self._last_t = 0.0
        self._lock = threading.RLock()
        self._slice = None      # (left_pin, right_pin, left_share, right_share) or None
        self._run = True
        self._thread = threading.Thread(target=self._slicer, daemon=True)
        self._thread.start()

    def _apply_dirs(self, left, right):
        """plain ON/OFF direction pins. Pins that must go OFF are switched off FIRST,
        then the ones that must go ON - so two pins are never ON together by mistake."""
        want = {config.LEFT_FWD_PIN: left > 0, config.LEFT_BACK_PIN: left < 0,
                config.RIGHT_FWD_PIN: right > 0, config.RIGHT_BACK_PIN: right < 0}
        for p, on in want.items():
            if not on:
                gpio.write(p, 0)
        for p, on in want.items():
            if on:
                gpio.write(p, 1)

    def _set_speed(self, left, right):
        if self._full:
            return                                  # driver PWM pins stay HIGH
        dl, dr = _duty(left), _duty(right)
        if config.SPEED_MODE == "per_side":
            gpio.pwm(config.LEFT_EN_PIN, dl, config.PWM_FREQ)
            gpio.pwm(config.RIGHT_EN_PIN, dr, config.PWM_FREQ)
        else:                                       # "common": same duty on both pins
            d = max(dl, dr)
            gpio.pwm(config.ENA, d, config.PWM_FREQ)
            gpio.pwm(config.ENB, d, config.PWM_FREQ)

    def _all_dir_off(self):
        for p in self._dir_pins:
            gpio.write(p, 0)

    def _slicer(self):
        """background thread: used only when BOTH wheels go the same way.
        The left and right pin take turns, so they are never ON together."""
        while self._run:
            with self._lock:
                st = self._slice
            if st is None:
                time.sleep(0.01)
                continue
            lp, rp, fl, fr = st
            T = self.PERIOD
            with self._lock:
                if self._slice is not st:
                    continue
                gpio.write(rp, 0)
                gpio.write(lp, 1)
            time.sleep(T * fl)
            with self._lock:
                if self._slice is not st:
                    continue
                gpio.write(lp, 0)
                gpio.write(rp, 1)
            time.sleep(T * fr)
            with self._lock:
                if self._slice is st:
                    gpio.write(rp, 0)
            idle = T * (1.0 - fl - fr)
            if idle > 0.0005:
                time.sleep(idle)

    def drive(self, left, right):
        """left / right speed from -100 (full reverse) to 100 (full forward)"""
        left, right = _clamp(left), _clamp(right)
        self.left, self.right = left, right

        # do not re-send the same PWM 20 times a second (it makes the motors stutter),
        # but do refresh once a second to be safe
        now = time.time()
        if (left, right) == self._last and now - self._last_t < 1.0:
            return
        self._last, self._last_t = (left, right), now

        same_way = left != 0 and right != 0 and (left > 0) == (right > 0)
        with self._lock:
            if same_way and config.SAME_DIRECTION_MODE == "slice":
                # BOTH wheels the same way: take turns (never both pins ON together)
                self._slice = None
                self._all_dir_off()
                lp = config.LEFT_FWD_PIN if left > 0 else config.LEFT_BACK_PIN
                rp = config.RIGHT_FWD_PIN if right > 0 else config.RIGHT_BACK_PIN
                fl, fr = _duty(left) / 100.0, _duty(right) / 100.0
                total = fl + fr
                if total > 1.0:                 # can only have 100 % of the time in total
                    fl, fr = fl / total, fr / total
                if not self._full:              # driver PWM pins: steady ON while slicing
                    gpio.pwm(config.ENA, 100, config.PWM_FREQ)
                    gpio.pwm(config.ENB, 100, config.PWM_FREQ)
                self._slice = (lp, rp, fl, fr)
            else:
                self._slice = None
                # 1. direction pins (plain levels, OFF first)
                self._apply_dirs(left, right)
                # 2. speed (driver PWM pins)
                self._set_speed(left, right)

    def forward(self, s=None):
        s = config.DRIVE_SPEED if s is None else s
        self.drive(s, s)

    def backward(self, s=None):
        s = config.DRIVE_SPEED if s is None else s
        self.drive(-s, -s)

    def spin_left(self, s=None):
        s = config.TURN_SPEED if s is None else s
        self.drive(-s, s)

    def spin_right(self, s=None):
        s = config.TURN_SPEED if s is None else s
        self.drive(s, -s)

    def stop(self):
        self.drive(0, 0)

    def close(self):
        self.stop()
        self._run = False


# ------------------------- TEST -------------------------------------
if __name__ == "__main__":
    print("PUT THE CAR ON A BOX so the wheels can turn freely, or hold it.")
    time.sleep(2)
    m = Motors()
    try:
        for name, l, r in [("LEFT side forward", 60, 0), ("LEFT side backward", -60, 0),
                           ("RIGHT side forward", 0, 60), ("RIGHT side backward", 0, -60),
                           ("BOTH forward", 60, 60), ("BOTH backward", -60, -60),
                           ("spin left", -60, 60), ("spin right", 60, -60)]:
            print(name)
            m.drive(l, r)
            time.sleep(2)
            m.stop()
            time.sleep(1)
        print("Done")
    finally:
        m.stop()
        gpio.close()
