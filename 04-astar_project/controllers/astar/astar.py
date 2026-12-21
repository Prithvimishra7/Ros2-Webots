"""
Project 4: grid map + A* path planning (e-puck, Webots R2025a).

1. PLAN:   turn the known map into a grid, and let A* find the shortest
           path from the start to the goal (see planner.py).
2. FOLLOW: drive from waypoint to waypoint with the Project 2
           go-to-goal controller, using odometry.

The robot never walks into the U trap that beat Project 3, because it
looks at the whole map BEFORE it moves.
"""
from controller import Supervisor
import math
import planner

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# ---------------- robot size ----------------
R = 0.0198       # wheel radius (m)  - use your calibrated value from Project 2
L = 0.0531           # wheel spacing (m) - use your calibrated value from Project 2
MAX_WHEEL = 6.28

# ---------------- driving ----------------
V_MAX = 0.08        # m/s
KV = 1.0
KW = 4.0
WAYPOINT_REACHED = 0.03   # 3 cm: good enough for points along the way
GOAL_REACHED = 0.015      # 1.5 cm: the final goal

# ---------------- devices ----------------
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

left_enc = robot.getDevice("left wheel sensor")
right_enc = robot.getDevice("right wheel sensor")
left_enc.enable(timestep)
right_enc.enable(timestep)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


robot.step(timestep)
prev_left = left_enc.getValue()
prev_right = right_enc.getValue()

# where the robot starts (read once from the simulator)
x, y, _ = robot.getSelf().getPosition()
o = robot.getSelf().getOrientation()
theta = math.atan2(o[3], o[0])

# ======== 1. PLAN ========
waypoints = planner.plan(start_xy=(x, y), goal_xy=planner.GOAL)
if waypoints is None:
    print("A* found no path - the goal is blocked!")
    waypoints = []
index = 0

log = open("driven_path.csv", "w")
log.write("x,y\n")
step = 0

# ======== 2. FOLLOW ========
while robot.step(timestep) != -1:
    # --- odometry (Project 2) ---
    left_now = left_enc.getValue()
    right_now = right_enc.getValue()
    dL = (left_now - prev_left) * R
    dR = (right_now - prev_right) * R
    prev_left, prev_right = left_now, right_now
    ds = (dL + dR) / 2
    dtheta = (dR - dL) / L
    x += ds * math.cos(theta + dtheta / 2)
    y += ds * math.sin(theta + dtheta / 2)
    theta = wrap(theta + dtheta)

    step += 1
    if step % 5 == 0:
        tx, ty, _ = robot.getSelf().getPosition()
        log.write(f"{tx:.4f},{ty:.4f}\n")

    if index >= len(waypoints):
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        continue

    # --- go-to-goal on the current waypoint (Project 2) ---
    gx, gy = waypoints[index]
    dx, dy = gx - x, gy - y
    distance = math.hypot(dx, dy)
    last = index == len(waypoints) - 1

    if distance < (GOAL_REACHED if last else WAYPOINT_REACHED):
        index += 1
        if index == len(waypoints):
            tx, ty, _ = robot.getSelf().getPosition()
            err = math.hypot(tx - gx, ty - gy) * 100
            print(f"Goal reached in {robot.getTime():.1f} s "
                  f"(really {err:.1f} cm from the goal)")
            log.flush()
        continue

    angle_error = wrap(math.atan2(dy, dx) - theta)
    v = min(V_MAX, KV * distance if last else V_MAX) * max(0.0, math.cos(angle_error))
    w = KW * angle_error

    left_motor.setVelocity(clamp((v - w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL))
    right_motor.setVelocity(clamp((v + w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL))

log.close()
