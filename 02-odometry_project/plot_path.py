"""
Plot the odometry path vs the true path from path_log.csv.

Run after the simulation:   python plot_path.py
(needs matplotlib:          pip install matplotlib)
Saves: media/odometry_vs_true.png
"""
import csv
import os
import matplotlib.pyplot as plt

LOG = os.path.join("controllers", "odometry", "path_log.csv")

t, ox, oy, tx, ty, err = [], [], [], [], [], []
with open(LOG) as f:
    for row in csv.DictReader(f):
        t.append(float(row["time"]))
        ox.append(float(row["odom_x"]))
        oy.append(float(row["odom_y"]))
        tx.append(float(row["true_x"]))
        ty.append(float(row["true_y"]))
        err.append(float(row["error_cm"]))

fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

ax1.plot(tx, ty, label="true path", linewidth=2)
ax1.plot(ox, oy, "--", label="odometry (what the robot thinks)", linewidth=1.5)
ax1.plot(0, 0, "ko", label="start")
ax1.set_title("Path: odometry vs reality")
ax1.set_xlabel("x (m)")
ax1.set_ylabel("y (m)")
ax1.axis("equal")
ax1.grid(alpha=0.3)
ax1.legend()

ax2.plot(t, err)
ax2.set_title("Odometry error over time")
ax2.set_xlabel("time (s)")
ax2.set_ylabel("error (cm)")
ax2.grid(alpha=0.3)

plt.tight_layout()
os.makedirs("media", exist_ok=True)
plt.savefig(os.path.join("media", "odometry_vs_true.png"), dpi=150)
print("Saved media/odometry_vs_true.png")
plt.show()
