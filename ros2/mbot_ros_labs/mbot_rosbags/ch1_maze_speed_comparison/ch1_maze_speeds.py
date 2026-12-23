"""Checkpoint 1 maze: compare /odom and /gyrodom paths, one figure per speed.

Usage: python3 ch1_maze_speeds.py [slow|fast]   (default: both figures)
"""
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
BAG_ROOT = os.path.dirname(HERE)
RUNS = {
    "slow": dict(dir="ch1_maze_slow", label=r"Slow run (0.2 m/s, $\pi/4$ rad/s)"),
    "fast": dict(dir="ch1_maze_fast", label=r"Fast run (0.8 m/s, $\pi$ rad/s)"),
}
ESTIMATORS = {
    "odom": dict(label="Odometry (wheels)", color="#1f77b4"),
    "gyrodom": dict(label="Gyrodometry (wheels + IMU)", color="#d95f02"),
}

# Commanded path: start at the origin, then the waypoints from mbot_nav/src/maze_publisher.cpp
MAZE = np.array([[0.0, 0.0], [0.61, 0.0], [0.61, -0.61], [1.22, -0.61], [1.22, 0.61],
                 [1.83, 0.61], [1.83, -0.61], [2.44, -0.61], [2.44, 0.0], [3.05, 0.0]])
C_REF = "0.55"

runs = sys.argv[1:] or list(RUNS)
for run in runs:
    if run not in RUNS:
        sys.exit(f"Unknown run '{run}'; use slow or fast")


def load(run, name):
    d = pd.read_csv(os.path.join(BAG_ROOT, RUNS[run]["dir"], "csv_output", f"{name}.csv"))
    return d["pose.pose.position.x"].to_numpy(), d["pose.pose.position.y"].to_numpy()


plt.rcParams.update({
    "font.family": "serif",
    "mathtext.fontset": "dejavuserif",
    "font.size": 9,
    "axes.labelsize": 9,
    "axes.titlesize": 9.5,
    "legend.fontsize": 8,
    "xtick.labelsize": 8,
    "ytick.labelsize": 8,
    "axes.linewidth": 0.7,
    "grid.linewidth": 0.5,
    "grid.alpha": 0.35,
    "lines.linewidth": 1.4,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.03,
})

print(f"{'Run':<6}{'Estimator':<14}{'End x [m]':>10}{'End y [m]':>10}{'End pos. error [cm]':>21}")
for run in runs:
    fig, ax = plt.subplots(figsize=(7.0, 2.6), constrained_layout=True)
    ax.plot(MAZE[:, 0], MAZE[:, 1], "--", color=C_REF, lw=1.0, label="Ground truth (commanded path)")
    ax.plot(0, 0, marker="*", color="k", ms=9, ls="none", label="Start", zorder=5)
    for name, e in ESTIMATORS.items():
        x, y = load(run, name)
        ax.plot(x, y, color=e["color"], label=e["label"])
        ax.plot(x[-1], y[-1], marker="o", color=e["color"], ms=4.5, mec="white", mew=0.6, ls="none")
        err = np.hypot(x[-1] - MAZE[-1, 0], y[-1] - MAZE[-1, 1])
        print(f"{run:<6}{name:<14}{x[-1]:>10.3f}{y[-1]:>10.3f}{err * 100:>21.1f}")
    ax.plot([], [], marker="o", color="0.4", ms=4.5, ls="none", label="End")

    ax.set_aspect("equal")
    ax.set_xlabel("$x$ [m]")
    ax.set_ylabel("$y$ [m]")
    ax.set_title(f"Maze path: {RUNS[run]['label']}")
    ax.grid(True)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=True, framealpha=0.95, edgecolor="0.8")

    out_name = f"ch1_maze_{run}_odom_vs_gyrodom"
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(HERE, f"{out_name}.{ext}"), dpi=300)
    print(f"Saved {out_name}.png and {out_name}.pdf in {HERE}")
