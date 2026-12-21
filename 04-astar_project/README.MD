# Grid Map + A* Path Planning (Webots)

An e-puck robot that **plans its whole route before moving**. The known map is turned into an
occupancy grid, A* finds the shortest path, and the robot drives it using wheel odometry.

It solves the problem my previous project couldn't: a **U-shaped trap**. A purely reactive
robot (potential fields) drives into the cup and gets stuck; this planner goes around it.

![A* plan vs the path the robot really drove](media/astar_path.png)

*Green: the A\* plan. Orange dashed: the path the robot really drove.*

**Demo video:** [reacting robot (trapped) vs planning robot (reached)](media/project4_reacting_vs_planning.mp4)

## Results

| | Reactive (Project 3, potential fields) | Planning (this project, A*) |
|---|---|---|
| Same map, same start, same goal | Gets stuck inside the U | Reaches the goal |
| Time to goal | never | **24.8 s** |
| Final error (default wheel values) | n/a | 4.8 cm |
| Final error (calibrated wheel values) | n/a | **3.7 cm** |

The remaining error is odometry drift: calibration removed part of it (the systematic part),
the rest is random wheel slip during the turns.

## How it works

**1. Occupancy grid**
The 2 m × 2 m room becomes a 40 × 40 grid of 5 cm squares: free, wall, or too close to a wall.
Walls are **inflated** by 6 cm, because the planner treats the robot as a point but the real
robot is about 7 cm wide.

**2. A\* search**
Every square gets a score `f = g + h`:
- `g` = real cost of the steps taken so far (1 straight, 1.414 diagonal)
- `h` = straight-line distance to the goal

A* always expands the square with the smallest `f`. Because a straight line never overestimates
the real distance, A* is guaranteed to find the shortest path, while checking far fewer squares
than Dijkstra (`h = 0`).

**3. Waypoints**
The path of 33 squares is reduced to 15 waypoints by keeping only the squares where the
direction changes.

**4. Follow the plan**
The robot drives from waypoint to waypoint with a go-to-goal controller (two P controllers on
distance and angle) and estimates its position with wheel odometry.

## Project structure

```
04-astar-path-planning/
├── worlds/astar.wbt              # room, walls, robot
├── controllers/
│   ├── astar/
│   │   ├── astar.py              # robot controller: plan once, then drive the waypoints
│   │   └── planner.py            # map + A* (runs without Webots: python planner.py)
│   └── avoid/
│       └── avoid.py              # Project 3 controller, for the comparison
├── plot_path.py                  # draws the map, the plan and the real path
└── media/
    ├── astar_path.png            # plan vs real path
    └── project4_reacting_vs_planning.mp4   # demo video
```

## Run it

1. Open `worlds/astar.wbt` in Webots (R2025a) and press **Play**.
   The console prints the grid map with the planned path, then the robot drives it.
2. To compare with the reactive robot: set the E-puck's `controller` field to `avoid`.
3. After a run, draw the paths:
   ```
   pip install matplotlib
   python plot_path.py
   ```
4. To plan without Webots: `python controllers/astar/planner.py`

## What I learned

- Reactive control is fast but gets trapped in local minima; global planning avoids them
- How occupancy grids and obstacle inflation work
- Why A* finds the shortest path (an admissible heuristic) and how it differs from Dijkstra
- Planning is only as good as the map: if the world changes, a fixed map is wrong.
  Real robots combine a global planner, a local controller and SLAM (as in ROS 2 Nav2)

## Part of a series

1. PID line follower
2. Go-to-goal with wheel odometry
3. Obstacle avoidance with potential fields
4. **Grid map + A\* path planning** (this repo)
5. Vision-guided pick and place with a UR5e arm (next)
