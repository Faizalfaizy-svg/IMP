# =====================================================================
#  sound_check.py  -  INSPECTION: react to a clap or an alarm.
#
#  When the microphone hears a CLAP or an ALARM tone (see microphone.py):
#    1. the robot pauses (SOUND_PAUSE_SECONDS, or until Resume is pressed)
#    2. a photo is saved from the camera (if the camera works)
#    3. one line is added to logs/sound_events.csv:
#       time, kind (clap/alarm), sound level, mode, LiDAR distances, photo name
# =====================================================================
import csv
import os
import time
from collections import deque

import config

HEADER = ["time", "kind", "level", "mode", "front_cm", "left_cm", "right_cm", "photo"]


class SoundCheck:
    def __init__(self, robot, log_dir):
        self.robot = robot
        self.photo_dir = os.path.join(log_dir, "photos")
        os.makedirs(self.photo_dir, exist_ok=True)
        self.csv_path = os.path.join(log_dir, "sound_events.csv")
        self._check_old_file()
        self.enabled = config.SOUND_CHECK_ON
        self.events = deque(maxlen=10)       # newest last
        self.paused_until = None
        self._last = 0.0
        self._load_recent()

    def _check_old_file(self):
        # an older log file has different columns - keep it under another name
        try:
            with open(self.csv_path, newline="") as f:
                first = f.readline().strip().split(",")
            if first != HEADER:
                os.replace(self.csv_path, self.csv_path + ".old")
        except FileNotFoundError:
            pass

    def _load_recent(self):
        try:
            with open(self.csv_path, newline="") as f:
                for row in csv.DictReader(f):
                    self.events.append(row)
        except FileNotFoundError:
            pass

    def heard(self, level, kind="sound"):
        """Called by the microphone when it hears a clap or an alarm."""
        now = time.time()
        if not self.enabled or now - self._last < config.SOUND_COOLDOWN:
            return
        self._last = now
        r = self.robot

        photo = ""
        if r.cam and r.cam.jpeg:
            photo = time.strftime("sound_%Y%m%d_%H%M%S.jpg")
            with open(os.path.join(self.photo_dir, photo), "wb") as f:
                f.write(r.cam.jpeg)

        d = r.distances()
        ok = r.lidar_ok()
        row = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "kind": kind,
            "level": level,
            "mode": r.mode,
            "front_cm": round(d["front"]) if ok else "",
            "left_cm": round(d["left"]) if ok else "",
            "right_cm": round(d["right"]) if ok else "",
            "photo": photo,
        }
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=HEADER)
            if new:
                w.writeheader()
            w.writerow(row)
        self.events.append(row)

        if config.SOUND_PAUSE_SECONDS > 0:
            self.paused_until = now + config.SOUND_PAUSE_SECONDS
        else:
            self.paused_until = float("inf")       # wait for Resume
        r.last_event = "%s heard (level %d) - paused, photo %s" % (kind, level, "saved" if photo else "not taken")
        print("[sound] %s, level %d -> paused" % (kind, level))

    def paused(self):
        return self.paused_until is not None and time.time() < self.paused_until

    def seconds_left(self):
        if not self.paused():
            return 0
        if self.paused_until == float("inf"):
            return -1
        return int(self.paused_until - time.time()) + 1

    def resume(self):
        self.paused_until = None

    def status(self):
        return {
            "enabled": self.enabled,
            "paused": self.paused(),
            "seconds_left": self.seconds_left(),
            "threshold": config.CLAP_THRESHOLD,
            "events": list(self.events)[::-1],      # newest first
        }
