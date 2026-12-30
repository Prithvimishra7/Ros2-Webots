# 4-DOF Robot Arm: ROS 2 Digital Twin

**Autodesk Fusion → URDF → ROS 2 (RViz) → Webots physics → real build**

I took the 4-DOF MG90S robot arm I designed in Autodesk Fusion
([CAD project here](https://github.com/Prithvimishra7/fusion-cad-portfolio/tree/main/05-robot-arm-4dof))
and turned it into a working digital twin. The simulated arm runs a real-physics pick-and-place, and I used it to check the servo sizing before building the real arm.

[![Watch the video](media/Robot_Arm_thumbnail.png)](media/Robot_Arm_ROS2_Webots.mp4)

*Click the image to watch the 42 s video.*

---

## Pipeline

| Stage | Tool | What it proves |
|---|---|---|
| 1. CAD | Autodesk Fusion | Geometry, joints, motion study, interference-free |
| 2. Robot description | URDF (written from the CAD geometry) | Links, joint axes, limits, masses, inertias |
| 3. Kinematics check | ROS 2 Jazzy + RViz | Joints move correctly with live sliders |
| 4. Physics | Webots R2025a | Gravity, friction, collisions, torque limits |
| 5. Control | Custom Python driver plugin | Executes `JointTrajectory` commands |
| 6. Validation | Torque feedback + hand calculation | Servo safety factor ≈ 3 |

| RViz (kinematics) | Webots: grasp | Webots: drop in bin | Torque test |
|---|---|---|---|
| ![](media/rviz.png) | ![](media/webots_grasp.png) | ![](media/webots_drop.png) | ![](media/webots_stretch.png) |

---

## The robot

| Joint | Connects | Axis | Limits |
|---|---|---|---|
| `base_joint` | base → turntable | Z | ±90° |
| `shoulder_joint` | turntable → upper arm | Y | ±90° |
| `elbow_joint` | upper arm → forearm | Y | ±90° |
| `gripper_joint` | forearm → moving jaw | Y | −23° (closed) to +20° (open) |
| `fixed_jaw_joint` | forearm → fixed jaw | fixed | — |

- **Actuators:** 4 × MG90S (modelled with `maxTorque 0.18 N·m` ≈ stall torque)
- **Masses:** printed parts from CAD volume × 0.6 g/cm³ (about 50% infill PLA), plus 13.4 g per servo
- **Meshes:** STL in link frames (mm, scaled 0.001)

---

## Servo sizing: is the MG90S strong enough?

The worst case for the shoulder is the arm **fully stretched out horizontally** (`--stretch`: shoulder 55°, elbow −55°), because every part is then as far from the shoulder as it can be.

**Holding torque:** τ = m · g · d (summed over all links)

| Part | Mass | Distance from shoulder (est.) | m · d |
|---|---|---|---|
| Upper arm | 19.1 g | ~45 mm | 0.86 g·m |
| Forearm (+ gripper servo) | 18.9 g | ~130 mm | 2.46 g·m |
| Fixed jaw | 4.0 g | ~188 mm | 0.75 g·m |
| Moving jaw | 6.0 g | ~196 mm | 1.18 g·m |
| **Total** | | | **5.25 g·m** |

τ = 0.00525 kg·m × 9.81 m/s² = 0.052 N·m ≈ **0.53 kg·cm** (hand calculation)

**Simulation:** Webots motor torque feedback (`enableTorqueFeedback` / `getTorqueFeedback`) while holding the pose:

| Joint | Simulated | Hand calc | MG90S stall | Safety factor | Load |
|---|---|---|---|---|---|
| Shoulder | **0.58 kg·cm** | ~0.53 kg·cm | 1.8 kg·cm | **3.1** | 32% |
| Elbow | 0.22 kg·cm | ~0.21 kg·cm | 1.8 kg·cm | 8.2 | 12% |

- Safety factor = available ÷ needed. Load = needed ÷ available.
- The shoulder runs at 32% of stall, inside the usual 30–50% guideline for continuous servo load. That leaves room for the extra torque needed to accelerate the arm, plus servo-to-servo variation.
- **Payload at full reach (~21 cm):** about 15 g comfortably (shoulder ≤ 50% of stall), about 58 g at the absolute stall limit.
- The joints held 55.0° / −55.0° for 10 s with zero droop.

---

## Engineering problems I solved

| Problem | Root cause | Fix |
|---|---|---|
| The Fusion URDF exporter only wrote `base_link` | The joints were *as-built joints*, which the exporter ignores | Wrote the URDF from the STEP geometry: link frames, axes, limits, masses |
| `arm_controller` never activated (`Switch controller timed out`) | A compatibility problem between `webots_ros2_control` and the newer `ros2_control` in Jazzy | Removed ros2_control and wrote a small Python driver plugin that interpolates `JointTrajectory` points and drives the motors directly |
| Webots couldn't connect from WSL2 | WSL DNS tunnelling hid the Windows host IP | `dnsTunneling=false` in `.wslconfig` |
| The bar tipped off its pedestal at start | Its centre of mass was 3 mm past the pedestal edge | Widened the pedestal |
| The open jaws pushed the bar | Only 0.7 mm clearance above it | Lowered the bar, giving 2.5 mm above and 11 mm below |
| The closing jaw slid the bar away instead of lifting it | **Measured, not guessed:** a supervisor log showed the jaw at the exact predicted position (4.9, 4.9, 147.7 mm), but the lower jaw met the bar at about 25°, so it acted as a ramp | Redesigned the jaw contact to about 5° → clean lift ✅ |

The bar's position comes from **forward kinematics** of the URDF chain. The predicted gripper pose matched the Webots measurement to 0.1 mm.

---

## Repository layout

```
robot_arm_description/        # URDF + meshes + RViz display
  urdf/robot_arm.urdf
  launch/display.launch.py    # robot_state_publisher + joint_state_publisher_gui + RViz
robot_arm_webots/             # Webots simulation
  worlds/robot_arm.wbt        # arm, pedestal, bar, bin
  robot_arm_webots/arm_driver.py   # custom Webots ↔ ROS 2 driver plugin
  resource/robot_arm_driver.urdf   # tells webots_ros2 which plugin to load
  launch/webots.launch.py
  scripts/pick_place.py       # sends JointTrajectory plans
media/
```

### `arm_driver.py` (driver plugin)
- **`init()`**: gets the 4 motors and position sensors, enables torque feedback, subscribes to `/arm_controller/joint_trajectory` and publishes `/joint_states`.
- **`step()`** (every 8 ms): linearly interpolates the active trajectory, calls `setPosition()` on each motor, publishes the joint states, and logs a `MEASURE` line (angles, torques, jaw and object positions) every 0.5 s.

### `pick_place.py` (task planner)
Builds a timed list of `[base, shoulder, elbow, gripper]` poses and publishes it as one `JointTrajectory`.

| Mode | What it does |
|---|---|
| *(default)* | Replays the Fusion motion study |
| `--cube` | Pick the bar off the pedestal and drop it in the bin |
| `--stretch` | Hold the worst-case pose for the torque test |
| `--home` | All joints to 0 |

---

## How to run

Tested on Windows 11 + WSL2 Ubuntu 24.04, ROS 2 Jazzy, Webots R2025a, `ros-jazzy-webots-ros2` 2025.0.

```bash
# build
cd ~/ros2_ws/src && git clone https://github.com/Prithvimishra7/Ros2-Webots.git
cd ~/ros2_ws && colcon build --packages-select robot_arm_description robot_arm_webots && source install/setup.bash

# RViz with joint sliders
ros2 launch robot_arm_description display.launch.py

# Webots (terminal 1)
ros2 launch robot_arm_webots webots.launch.py
# commands (terminal 2)
ros2 run robot_arm_webots pick_place.py --cube
ros2 run robot_arm_webots pick_place.py --stretch
```

WSL2 notes: set `WEBOTS_HOME=/mnt/c/Webots`, and put `[wsl2] dnsTunneling=false` in `C:\Users\<you>\.wslconfig`.

---

## Next

- Real build: ESP32 + 4 × MG90S on a 5 V / ≥3 A supply (common ground, 1000 µF capacitor, servos never powered from the ESP32)
- Drive the real servos from the same `JointTrajectory` commands

---

**Prithvi Mishra**, mechanical design · EV & robotics · [GitHub](https://github.com/Prithvimishra7)

MIT License
