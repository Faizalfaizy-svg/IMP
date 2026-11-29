# =====================================================================
#  battery_report.py  -  makes the BATTERY STUDY table + graph for the report.
#
#  Run it after doing some battery runs:   python3 battery_report.py
#  It reads logs/battery_runs/summary.csv and saves:
#     logs/battery_report.png  - driving time and estimated distance per run
#  and prints the table so you can copy it into the report.
#
#  Needs matplotlib:  pip3 install --break-system-packages matplotlib
# =====================================================================
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SUMMARY = os.path.join(HERE, "logs", "battery_runs", "summary.csv")
OUT = os.path.join(HERE, "logs", "battery_report.png")


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def main():
    if not os.path.exists(SUMMARY):
        print("No battery runs yet. Start one on the web page (Battery study > Start).")
        return
    with open(SUMMARY, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        print("The summary file is empty.")
        return

    print("%-22s %9s %8s %8s %8s %10s %10s" %
          ("run", "minutes", "V start", "V end", "drop", "driving s", "est. m"))
    labels, minutes, dist = [], [], []
    for r in rows:
        dur = (num(r["duration_s"]) or 0) / 60.0
        print("%-22s %9.1f %8s %8s %8s %10s %10s" %
              (r["label"][:22], dur, r["v_start"] or "-", r["v_end"] or "-", r["v_drop"] or "-",
               r["driving_s"], r["est_distance_m"]))
        labels.append(r["label"])
        minutes.append(dur)
        dist.append(num(r["est_distance_m"]) or 0)

    fig, ax = plt.subplots(figsize=(9, 5), dpi=150)
    x = range(len(labels))
    ax.bar([i - 0.2 for i in x], minutes, width=0.4, label="Run time (minutes)")
    ax.set_ylabel("Run time (minutes)")
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels, rotation=20, ha="right")
    ax2 = ax.twinx()
    ax2.bar([i + 0.2 for i in x], dist, width=0.4, color="#e08a00", label="Estimated distance (m)")
    ax2.set_ylabel("Estimated distance (m)")
    ax.set_title("Battery study - run time and estimated distance per run")
    ax.grid(alpha=0.3)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper right")
    fig.tight_layout()
    fig.savefig(OUT)
    print("\nGraph saved to:", OUT)


if __name__ == "__main__":
    main()
