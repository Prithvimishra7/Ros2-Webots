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

The robot drove a 30 cm square for 5 laps. At each corner it compared where it
*thought* it was with where it *really* was:

| After lap | Error |
|---|---|
| 1 | 6.1 cm |
| 2 | 13.2 cm |
| 3 | 21.0 cm |
| 4 | 27.3 cm |
| 5 | 32.1 cm |

At the first corner of lap 5 the robot believed it was at (0.29, 0) while it was
really back at the start (0, 0), 29 cm away.

**Analysis:** the error grew by almost the same amount every lap (~6–7 cm), the
sign of **systematic** error. Fitting the 20 corner readings showed the robot was
turning about **5° short at every corner** and driving about 3.5% short on the
straights (wheel slip when turning on the spot).

**Calibration:** the fit gave effective wheel values `R = 0.0198 m` and
`L = 0.0531 m` (instead of 0.0205 and 0.052). Using them in my
[A* project](../04-astar-path-planning/) reduced the final goal error from
4.8 cm to 3.7 cm. The remaining error is random (slip), which calibration can't remove.
## What I learned

- Differential-drive kinematics: turning wheel speeds into motion, and back
- Why angle wrapping matters (without it the robot spins the long way round)
- Dead-reckoning drift: small errors, especially in heading, add up and are never corrected
- Why real robots need extra sensing (lidar, cameras, maps) on top of odometry

## Next

Project 3: reach the goal while avoiding obstacles.
