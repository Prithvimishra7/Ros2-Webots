"""
Draw the grid map, the A* plan and (after a run) the path the robot really drove.

Run from the astar_project folder:   python plot_path.py
(needs matplotlib:                    pip install matplotlib)
Saves: media/astar_path.png
"""
import csv
import os
import sys

sys.path.insert(0, os.path.join("controllers", "astar"))
import planner
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

grid = planner.build_grid()
start, goal = planner.to_cell(*planner.START), planner.to_cell(*planner.GOAL)
path = planner.astar(grid, start, goal)
waypoints = planner.plan(show=False)

fig, ax = plt.subplots(figsize=(7, 7))
a = planner.ARENA
ax.imshow(grid, origin="lower", extent=(-a, a, -a, a),
          cmap=ListedColormap(["white", "#5a4632", "#e8dccb"]), vmin=0, vmax=2)

if path:
    px, py = zip(*[planner.to_world(r, c) for r, c in path])
    ax.plot(px, py, "-", color="#1D9E75", linewidth=2, label="A* path (grid squares)")
    wx, wy = zip(*waypoints)
    ax.plot(wx, wy, "o", color="#1D9E75", markersize=4, label="waypoints")

log = os.path.join("controllers", "astar", "driven_path.csv")
if os.path.exists(log):
    with open(log) as f:
        rows = list(csv.DictReader(f))
    if rows:
        ax.plot([float(r["x"]) for r in rows], [float(r["y"]) for r in rows],
                "--", color="#D85A30", linewidth=1.5, label="robot's real path")

ax.plot(*planner.START, "s", color="green", markersize=10, label="start")
ax.plot(*planner.GOAL, "*", color="red", markersize=14, label="goal")
ax.set_title("Grid map + A* path planning")
ax.set_xlabel("x (m)")
ax.set_ylabel("y (m)")
ax.legend(loc="lower left", fontsize=8)
plt.tight_layout()
os.makedirs("media", exist_ok=True)
plt.savefig(os.path.join("media", "astar_path.png"), dpi=150)
print("Saved media/astar_path.png")
plt.show()
