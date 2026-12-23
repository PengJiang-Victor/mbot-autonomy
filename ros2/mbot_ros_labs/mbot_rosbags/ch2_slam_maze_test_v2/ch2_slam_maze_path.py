"""Checkpoint 2 maze: SLAM estimated pose (/estimated_pose), wheel odometry (/odom) and
gyrodometry (/gyrodom) along the Checkpoint 1 maze path.

Generate the CSVs first (from this folder):
    ros2 unbag <bag>_0.mcap --config ros2unbag_config.json
Then run:
    python3 ch2_slam_maze_path.py
"""
import os

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
CSV_DIR = os.path.join(HERE, "csv_output")
OUT_NAME = "ch2_slam_maze_estimated_pose"

# Commanded path: start at the origin, then the waypoints from mbot_nav/src/maze_publisher.cpp
# (same reference as ch1_maze_speed_comparison/ch1_maze_speeds.py)
MAZE = np.array([[0.0, 0.0], [0.61, 0.0], [0.61, -0.61], [1.22, -0.61], [1.22, 0.61],
                 [1.83, 0.61], [1.83, -0.61], [2.44, -0.61], [2.44, 0.0], [3.05, 0.0]])
C_REF = "0.55"
# SLAM's map frame is initialized at the odometry pose at startup, so both share the same origin.
ESTIMATORS = {
    "odom": dict(label="Odometry (wheels)", color="#1f77b4"),
    "gyrodom": dict(label="Gyrodometry (wheels + IMU)", color="#d95f02"),
    "estimated_pose": dict(label="SLAM estimated pose", color="#2ca02c"),
}


def load(name):
    d = pd.read_csv(os.path.join(CSV_DIR, f"{name}.csv"))
    t = (d["header.stamp.sec"] + d["header.stamp.nanosec"] * 1e-9).to_numpy()
    x = d["pose.pose.position.x"].to_numpy()
    y = d["pose.pose.position.y"].to_numpy()
    theta = 2.0 * np.arctan2(d["pose.pose.orientation.z"], d["pose.pose.orientation.w"]).to_numpy()
    return t, x, y, theta, d["header.frame_id"].iloc[0]


def distance_to_path(px, py, path):
    """Shortest distance from each point (px, py) to the polyline `path`."""
    p = np.c_[px, py][:, None, :]                       # (N, 1, 2)
    a, b = path[:-1][None], path[1:][None]               # (1, M, 2)
    ab = b - a
    t = np.clip(np.sum((p - a) * ab, axis=2) / np.sum(ab * ab, axis=2), 0.0, 1.0)
    closest = a + t[..., None] * ab
    return np.min(np.linalg.norm(p - closest, axis=2), axis=1)


data = {name: load(name) for name in ESTIMATORS}

print(f"{'Estimator':<16}{'Frame':<7}{'N':>6}{'End x [m]':>11}{'End y [m]':>11}{'End th [deg]':>14}"
      f"{'End err [cm]':>14}{'Path mean [cm]':>16}{'Path RMS [cm]':>15}{'Path max [cm]':>15}")
for name, (t, x, y, theta, frame) in data.items():
    cross = distance_to_path(x, y, MAZE)
    end_err = np.hypot(x[-1] - MAZE[-1, 0], y[-1] - MAZE[-1, 1])
    print(f"{name:<16}{frame:<7}{len(x):>6}{x[-1]:>11.3f}{y[-1]:>11.3f}{np.degrees(theta[-1]):>14.1f}"
          f"{end_err * 100:>14.1f}{cross.mean() * 100:>16.1f}{np.sqrt(np.mean(cross ** 2)) * 100:>15.1f}"
          f"{cross.max() * 100:>15.1f}")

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

fig, ax = plt.subplots(figsize=(7.0, 2.6), constrained_layout=True)
ax.plot(MAZE[:, 0], MAZE[:, 1], "--", color=C_REF, lw=1.0, label="Ground truth (commanded path)")
ax.plot(0, 0, marker="*", color="k", ms=9, ls="none", label="Start", zorder=5)
for name, e in ESTIMATORS.items():
    _, x, y, _, _ = data[name]
    ax.plot(x, y, color=e["color"], label=e["label"])
    ax.plot(x[-1], y[-1], marker="o", color=e["color"], ms=4.5, mec="white", mew=0.6, ls="none")
ax.plot([], [], marker="o", color="0.4", ms=4.5, ls="none", label="End")

ax.set_aspect("equal")
ax.set_xlabel("$x$ [m]")
ax.set_ylabel("$y$ [m]")
ax.set_title("Maze path: SLAM estimated pose vs. odometry and gyrodometry")
ax.grid(True)
ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=True, framealpha=0.95, edgecolor="0.8")

for ext in ("png", "pdf"):
    fig.savefig(os.path.join(HERE, f"{OUT_NAME}.{ext}"), dpi=300)
print(f"Saved {OUT_NAME}.png and {OUT_NAME}.pdf in {HERE}")
