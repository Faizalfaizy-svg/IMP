# =====================================================================
#  motor_test.py  -  finds out how YOUR car is wired and fixes config.py.
#
#  PART 1: switches each of the 4 direction pins ON for 2 seconds and asks
#          what the wheels did.
#  PART 2: finds out which driver PWM pin each side listens to.
#  PART 3: checks that BOTH wheels can go forward (and backward) together.
#  It only uses plain ON / OFF levels (no PWM), so it always works.
#  At the end it writes the result into config.py for you.
#
#  HOW TO RUN:  put the car on a box (wheels in the air), stop main.py,
#  then run this file:   python3 motor_test.py
#
#  "forward" means: the way the LiDAR / front of the car faces.
#  Look at the car from BEHIND, so LEFT is your left hand.
# =====================================================================
import os
import re
import time

import config
import gpio

DIR_PINS = [("GPIO17 (header pin 11)", config.IN1),
            ("GPIO27 (header pin 13)", config.IN2),
            ("GPIO22 (header pin 15)", config.IN3),
            ("GPIO5  (header pin 29)", config.IN4)]
EN12, EN13 = config.ENA, config.ENB


def ask(question, allowed):
    while True:
        a = input(question).strip().lower()
        if a in allowed:
            return a
        print("   please type one of:", " / ".join(allowed))


def set_en(pins_on):
    for p in (EN12, EN13):
        gpio.write(p, 1 if p in pins_on else 0)


def derive_gate(moved):
    """moved = dict: 'none', 'e12', 'e13', 'both' -> True/False"""
    if moved["none"]:
        return "free"
    a, b = moved.get("e12"), moved.get("e13")
    if a and b:
        return "either"
    if a:
        return EN12
    if b:
        return EN13
    if moved.get("both"):
        return "both"
    return "never"


def main():
    print(__doc__)
    for p in [pin for _, pin in DIR_PINS] + [EN12, EN13]:
        gpio.output(p, 0)

    # ------------------------------ PART 1 ------------------------------
    print("===== PART 1 of 3 : direction pins =====")
    results = {}
    for name, pin in DIR_PINS:
        input("\nPress ENTER to switch ON  %s  and WATCH the wheels ..." % name)
        set_en((EN12, EN13))
        gpio.write(pin, 1)
        time.sleep(2)
        gpio.write(pin, 0)
        set_en(())
        side = ask("Which side's wheels turned?  l = LEFT, r = RIGHT, n = none: ", ("l", "r", "n"))
        way = None
        if side != "n":
            way = ask("Which way did they turn?  f = forward, b = backward: ", ("f", "b"))
        results[pin] = (side, way)

    mapping, bad = {}, False
    for name, pin in DIR_PINS:
        side, way = results[pin]
        if side == "n":
            print("  %s did nothing  -> check that wire (and the battery switch / fuse)." % name)
            bad = True
            continue
        key = (side, way)
        if key in mapping:
            print("  %s and another pin both do '%s %s'  -> check the wires."
                  % (name, "LEFT" if side == "l" else "RIGHT", "forward" if way == "f" else "backward"))
            bad = True
        mapping[key] = pin
    if bad or len(mapping) != 4:
        print("\nNot all 4 moves were found, so nothing was saved. Fix the wires and run again.")
        return
    lines = {"LEFT_FWD_PIN": mapping[("l", "f")], "LEFT_BACK_PIN": mapping[("l", "b")],
             "RIGHT_FWD_PIN": mapping[("r", "f")], "RIGHT_BACK_PIN": mapping[("r", "b")]}

    # ------------------------------ PART 2 ------------------------------
    print("\n===== PART 2 of 3 : driver PWM pins (GPIO12 = pin 32, GPIO13 = pin 33) =====")
    gates = {}
    for side_name, fwd in (("LEFT", lines["LEFT_FWD_PIN"]), ("RIGHT", lines["RIGHT_FWD_PIN"])):
        moved = {}
        for cond, ens, label in (("none", (), "NEITHER PWM pin on"),
                                 ("e12", (EN12,), "only PWM pin GPIO12 (pin 32) on"),
                                 ("e13", (EN13,), "only PWM pin GPIO13 (pin 33) on"),
                                 ("both", (EN12, EN13), "BOTH PWM pins on")):
            if cond == "both" and (moved["e12"] or moved["e13"]):
                moved[cond] = True
                continue
            if cond in ("e12", "e13") and moved["none"]:
                moved[cond] = True
                continue
            input("\nPress ENTER - %s forward, %s ..." % (side_name, label))
            set_en(ens)
            gpio.write(fwd, 1)
            time.sleep(2)
            gpio.write(fwd, 0)
            set_en(())
            moved[cond] = ask("Did the %s wheels turn forward?  y / n: " % side_name, ("y", "n")) == "y"
        gates[side_name] = derive_gate(moved)

    gl, gr = gates["LEFT"], gates["RIGHT"]
    if "never" in (gl, gr):
        print("\nA side did not move with any PWM setting, so nothing was saved.")
        print("Check the PWM wires (pins 32 and 33) and the driver power, then run again.")
        return
    if "free" in (gl, gr):
        mode = "full"
        lines["SPEED_MODE"] = '"full"'
        print("\nYour drivers ignore the PWM pins, so the wheels always run at full speed.")
    elif isinstance(gl, int) and isinstance(gr, int) and gl != gr:
        mode = "per_side"
        lines["SPEED_MODE"] = '"per_side"'
        lines["LEFT_EN_PIN"] = gl
        lines["RIGHT_EN_PIN"] = gr
    else:
        mode = "common"
        lines["SPEED_MODE"] = '"common"'

    # ------------------------------ PART 3 ------------------------------
    print("\n===== PART 3 of 3 : BOTH wheels the same way =====")
    both_ok = True
    for name, lp, rp, word in (("BOTH forward", lines["LEFT_FWD_PIN"], lines["RIGHT_FWD_PIN"], "forward"),
                               ("BOTH backward", lines["LEFT_BACK_PIN"], lines["RIGHT_BACK_PIN"], "backward")):
        input("\nPress ENTER - %s (both wheels at the same time) ..." % name)
        set_en((EN12, EN13))
        gpio.write(lp, 1)
        gpio.write(rp, 1)
        time.sleep(2)
        gpio.write(lp, 0)
        gpio.write(rp, 0)
        set_en(())
        if ask("Did BOTH wheels turn %s?  y / n: " % word, ("y", "n")) == "n":
            both_ok = False
    if both_ok:
        lines["SAME_DIRECTION_MODE"] = '"static"'
    else:
        lines["SAME_DIRECTION_MODE"] = '"slice"'
        print("\nBoth wheels do NOT turn together, so the code will make the two sides take turns")
        print("(works, but about half speed). To get full speed, check the motor wires: BOTH wires of")
        print("the LEFT motor must go to the SAME driver, and both wires of the RIGHT motor to the other.")

    print("\n================  RESULT  ================")
    print("These lines go into config.py:\n")
    for k, v in lines.items():
        print("%s = %s" % (k, v))
    if ask("\nSave them into config.py now?  y = yes, n = no: ", ("y", "n")) == "y":
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config.py")
        with open(path) as f:
            text = f.read()
        for k, v in lines.items():
            text, n = re.subn(r"^%s\s*=\s*[\w\"]+" % k, "%s = %s" % (k, v), text, flags=re.M)
            if n != 1:
                print("Could not change %s - please type it into config.py yourself." % k)
        with open(path, "w") as f:
            f.write(text)
        print("Saved. (If main.py is open in Thonny, close and open it again.)")
    print("\nNow run motors.py once. BOTH forward must drive the car forward.")


if __name__ == "__main__":
    try:
        main()
    finally:
        for p in [pin for _, pin in DIR_PINS] + [EN12, EN13]:
            try:
                gpio.write(p, 0)
            except Exception:
                pass
        gpio.close()
