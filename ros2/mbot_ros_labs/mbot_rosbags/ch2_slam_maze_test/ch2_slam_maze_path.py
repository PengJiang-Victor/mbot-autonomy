"""Checkpoint 2 maze: SLAM estimated pose (/estimated_pose) along the Checkpoint 1 maze path.

Generate the CSV first (from this folder):
    ros2 unbag ch2_slam_maze_test_0.mcap --config ros2unbag_config.json
Then run:
    python3 ch2_slam_maze_path.py
"""
import os

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
CSV = os.path.join(HERE, "csv_output", "estimated_pose.csv")
OUT_NAME = "ch2_slam_maze_estimated_pose"

# Commanded path: start at the origin, then the waypoints from mbot_nav/src/maze_publisher.cpp
# (same reference as ch1_maze_speed_comparison/ch1_maze_speeds.py)
MAZE = np.array([[0.0, 0.0], [0.61, 0.0], [0.61, -0.61], [1.22, -0.61], [1.22, 0.61],
                 [1.83, 0.61], [1.83, -0.61], [2.44, -0.61], [2.44, 0.0], [3.05, 0.0]])
C_REF, C_EST = "0.55", "#2ca02c"


def distance_to_path(px, py, path):
    """Shortest distance from each point (px, py) to the polyline `path`."""
    p = np.c_[px, py][:, None, :]                       # (N, 1, 2)
    a, b = path[:-1][None], path[1:][None]               # (1, M, 2)
    ab = b - a
    t = np.clip(np.sum((p - a) * ab, axis=2) / np.sum(ab * ab, axis=2), 0.0, 1.0)
    closest = a + t[..., None] * ab
    return np.min(np.linalg.norm(p - closest, axis=2), axis=1)


d = pd.read_csv(CSV)
x = d["pose.pose.position.x"].to_numpy()
y = d["pose.pose.position.y"].to_numpy()
theta = 2.0 * np.arctan2(d["pose.pose.orientation.z"], d["pose.pose.orientation.w"]).to_numpy()
t = (d["header.stamp.sec"] + d["header.stamp.nanosec"] * 1e-9).to_numpy()
t -= t[0]

cross = distance_to_path(x, y, MAZE)
end_err = np.hypot(x[-1] - MAZE[-1, 0], y[-1] - MAZE[-1, 1])

print(f"Estimated poses: {len(x)} over {t[-1]:.1f} s (frame: {d['header.frame_id'].iloc[0]})")
print(f"End pose: x = {x[-1]:.3f} m, y = {y[-1]:.3f} m, theta = {np.degrees(theta[-1]):.1f} deg")
print(f"End position error vs final waypoint ({MAZE[-1, 0]:.2f}, {MAZE[-1, 1]:.2f}): {end_err * 100:.1f} cm")
print(f"Distance from commanded path: mean {cross.mean() * 100:.1f} cm, "
      f"RMS {np.sqrt(np.mean(cross ** 2)) * 100:.1f} cm, max {cross.max() * 100:.1f} cm")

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
ax.plot(x, y, color=C_EST, label="SLAM estimated pose")
ax.plot(x[-1], y[-1], marker="o", color=C_EST, ms=4.5, mec="white", mew=0.6, ls="none", label="End")

ax.set_aspect("equal")
ax.set_xlabel("$x$ [m]")
ax.set_ylabel("$y$ [m]")
ax.set_title("Maze path: SLAM estimated pose")
ax.grid(True)
ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), frameon=True, framealpha=0.95, edgecolor="0.8")

for ext in ("png", "pdf"):
    fig.savefig(os.path.join(HERE, f"{OUT_NAME}.{ext}"), dpi=300)
print(f"Saved {OUT_NAME}.png and {OUT_NAME}.pdf in {HERE}")
