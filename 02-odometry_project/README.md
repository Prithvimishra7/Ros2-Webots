# Go-to-Goal with Wheel Odometry (Webots)

An e-puck robot that drives to target points **using only its wheel encoders**:
no GPS, no camera. It estimates its own position by counting wheel rotations
(odometry / dead reckoning), then steers to each goal.

The robot drives a square, lap after lap. At every corner it compares where it
*thinks* it is with where it *really* is, showing how dead-reckoning error builds up.

<!-- ![Demo](media/demo.gif) -->
<!-- ![Odometry vs true path](media/odometry_vs_true.png) -->

## How it works

**1. Odometry: "where am I?"** Every step, from the wheel encoders:

```
dL, dR  = distance each wheel rolled  = Δangle × wheel radius
ds      = (dL + dR) / 2               centre moved the average
dθ      = (dR − dL) / axle length     turned by the difference
x += ds·cos(θ + dθ/2),  y += ds·sin(θ + dθ/2),  θ += dθ
```

**2. Go-to-goal: "how do I get there?"**

```
distance    = √(dx² + dy²)
angle_error = atan2(dy, dx) − θ        (wrapped to [−π, π])
v = Kv · distance · max(0, cos(angle_error))   forward speed
ω = Kw · angle_error                           turn rate
left wheel  = (v − ω·L/2) / R
right wheel = (v + ω·L/2) / R
```

The `cos(angle_error)` term makes the robot turn toward the goal before driving,
instead of swinging out in a wide arc.

## Run it

1. Open `worlds/odometry.wbt` in Webots (R2025a) and press **Play**.
2. Watch the console: at each corner it prints the odometry estimate, the true position and the error.
3. After the run, plot the paths:
   ```
   pip install matplotlib
   python plot_path.py
   ```

Change `LAPS`, `SIDE`, `KV` and `KW` at the top of `controllers/odometry/odometry.py`.

## Results

| Laps | Final error |
|---|---|
| 1 | _ cm |
| 5 | _ cm |
| 10 | _ cm |

## What I learned

- Differential-drive kinematics: turning wheel speeds into motion, and back
- Why angle wrapping matters (without it the robot spins the long way round)
- Dead-reckoning drift: small errors, especially in heading, add up and are never corrected
- Why real robots need extra sensing (lidar, cameras, maps) on top of odometry

## Next

Project 3: reach the goal while avoiding obstacles.
