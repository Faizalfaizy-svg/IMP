# =====================================================================
#  battery_study.py  -  RESEARCH: how long / how far one battery charge lasts.
#
#  The car has NO battery sensor, so you measure the battery voltage
#  yourself with a multimeter and type it in:
#     start a run on the web page: give a name (e.g. "speed 60") and the
#     battery voltage from the multimeter. When you stop the run, type the
#     voltage again.
#
#  Every second one line is written to logs/battery_runs/<run>.csv:
#     elapsed_s, time, mode, left, right, driving_s, est_distance_m, front_cm
#  When the run stops, one summary line goes to logs/battery_runs/summary.csv
#     (with both voltages, so you can work out the voltage drop).
#
#  est_distance_m = speed x time x SPEED_MPS_AT_100 (set it in config.py).
#  Make the graph for your report:  python3 battery_report.py
# =====================================================================
import csv
import os
import re
import threading
import time

import config

ROW = ["elapsed_s", "time", "mode", "left", "right", "driving_s", "est_distance_m", "front_cm"]
SUMMARY = ["run", "label", "started", "duration_s", "v_start", "v_end", "v_drop",
           "driving_s", "est_distance_m", "ended_because"]


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


class BatteryStudy(threading.Thread):
    def __init__(self, robot, log_dir):
        super().__init__(daemon=True)
        self.robot = robot
        self.dir = os.path.join(log_dir, "battery_runs")
        os.makedirs(self.dir, exist_ok=True)
        self.summary_path = os.path.join(self.dir, "summary.csv")
        self.lock = threading.Lock()
        self.active = False
        self.running = True

    # ---------- control ----------
    def start_run(self, label, volts=None):
        with self.lock:
            if self.active:
                return False
            label = re.sub(r"[^A-Za-z0-9 _-]", "", label or "").strip()[:30] or "run"
            self.name = time.strftime("run_%Y%m%d_%H%M%S_") + label.replace(" ", "_")
            self.label = label
            self.path = os.path.join(self.dir, self.name + ".csv")
            self.f = open(self.path, "w", newline="")
            self.w = csv.writer(self.f)
            self.w.writerow(ROW)
            self.t0 = self.t_last = time.time()
            self.v_start = _num(volts)
            self.drive_s = 0.0
            self.dist = 0.0
            self.active = True
        print("[study] started", self.name)
        return True

    def stop_run(self, because="stopped by user", volts=None):
        with self.lock:
            if not self.active:
                return False
            self.active = False
            self.f.close()
            v_end = _num(volts)
            new = not os.path.exists(self.summary_path)
            with open(self.summary_path, "a", newline="") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(SUMMARY)
                drop = (self.v_start - v_end) if self.v_start and v_end else None
                w.writerow([self.name, self.label, time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0)),
                            round(time.time() - self.t0), fmt(self.v_start), fmt(v_end), fmt(drop),
                            round(self.drive_s), round(self.dist, 1), because])
        print("[study] stopped", self.name, "-", because)
        return True

    # ---------- sampling ----------
    def run(self):
        while self.running:
            time.sleep(config.STUDY_SAMPLE_SECONDS)
            if self.active:
                try:
                    self._sample()
                except Exception as e:
                    print("[study] sample error:", e)

    def _sample(self):
        r = self.robot
        now = time.time()
        left, right = r.motors.left, r.motors.right
        dt = now - self.t_last
        self.t_last = now
        if left or right:
            self.drive_s += dt
            # average wheel speed (0-100) -> metres per second
            self.dist += dt * config.SPEED_MPS_AT_100 * (abs(left) + abs(right)) / 200.0
        d = r.distances()
        with self.lock:
            if not self.active:
                return
            self.w.writerow([round(now - self.t0, 1), time.strftime("%H:%M:%S"), r.mode, left, right,
                             round(self.drive_s, 1), round(self.dist, 1),
                             round(d["front"]) if r.lidar_ok() else ""])
            self.f.flush()

    # ---------- for the web page ----------
    def status(self):
        s = {"active": self.active}
        if self.active:
            s.update(name=self.name, label=self.label, elapsed=round(time.time() - self.t0),
                     v_start=self.v_start, driving_s=round(self.drive_s),
                     est_distance_m=round(self.dist, 1))
        s["runs"] = self.past_runs()
        return s

    def past_runs(self, n=6):
        try:
            with open(self.summary_path, newline="") as f:
                rows = list(csv.DictReader(f))
            return rows[-n:][::-1]
        except FileNotFoundError:
            return []

    def stop(self):
        self.stop_run("robot shut down")
        self.running = False


def fmt(v):
    return "%.2f" % v if v else ""
