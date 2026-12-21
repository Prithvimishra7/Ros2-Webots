"""

Project 2: go-to-goal with wheel odometry (e-puck, Webots R2025a).

The robot drives a square, lap after lap, using ONLY its wheel encoders to
know where it is (odometry / dead reckoning). It never sees its true position;
the true position is only read for comparison and logging.

Output:
  - console: at each corner, where the robot THINKS it is vs where it REALLY is
  - path_log.csv: odometry path vs true path (plot it with plot_path.py)

World setup: e-puck at translation 0 0 0, rotation 0 0 1 0, supervisor TRUE.
"""
from controller import Supervisor
import math

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# ---------------- robot size ----------------
R = 0.01983        # wheel radius (m)
L = 0.0531         # distance between the wheels (m)
MAX_WHEEL = 6.28    # wheel speed limit (rad/s)

# ---------------- settings you can change ----------------
SIDE = 0.3          # square side (m)
LAPS = 5            # try 10 to see more drift
KV = 0.5            # forward speed gain  (v = KV * distance)
KW = 4.0            # turning gain        (w = KW * angle_error)
V_MAX = 0.10        # max forward speed (m/s)
REACHED = 0.01      # goal counts as reached within 1 cm
LOG_FILE = "path_log.csv"

corners = [(SIDE, 0.0), (SIDE, SIDE), (0.0, SIDE), (0.0, 0.0)]
goals = corners * LAPS

# ---------------- devices ----------------
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(float("inf"))      # velocity mode
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

left_enc = robot.getDevice("left wheel sensor")
right_enc = robot.getDevice("right wheel sensor")
left_enc.enable(timestep)
right_enc.enable(timestep)

robot.step(timestep)                      # encoders need one step first
prev_left = left_enc.getValue()
prev_right = right_enc.getValue()

x, y, theta = 0.0, 0.0, 0.0               # where the robot THINKS it is
goal_index = 0
step = 0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(angle):
    """Keep an angle in [-pi, pi] so the robot never turns the long way round."""
    return math.atan2(math.sin(angle), math.cos(angle))


def true_position():
    tx, ty, _ = robot.getSelf().getPosition()
    return tx, ty


log = open(LOG_FILE, "w")
log.write("time,odom_x,odom_y,true_x,true_y,error_cm\n")
print(f"Driving a {SIDE} m square, {LAPS} laps, using wheel encoders only...")

while robot.step(timestep) != -1:
    # ======== PART 1: ODOMETRY - "where am I?" ========
    left_now = left_enc.getValue()
    right_now = right_enc.getValue()
    dL = (left_now - prev_left) * R          # distance rolled by left wheel
    dR = (right_now - prev_right) * R        # distance rolled by right wheel
    prev_left, prev_right = left_now, right_now

    ds = (dL + dR) / 2                       # centre moved the average
    dtheta = (dR - dL) / L                   # turned by the difference
    x += ds * math.cos(theta + dtheta / 2)
    y += ds * math.sin(theta + dtheta / 2)
    theta = wrap(theta + dtheta)

    # log the path every 5 steps (for the plot)
    step += 1
    if step % 5 == 0:
        tx, ty = true_position()
        err = math.hypot(x - tx, y - ty) * 100
        log.write(f"{robot.getTime():.3f},{x:.4f},{y:.4f},{tx:.4f},{ty:.4f},{err:.2f}\n")

    # all goals done -> stop
    if goal_index >= len(goals):
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        continue

    # ======== PART 2: GO-TO-GOAL - "how do I get there?" ========
    gx, gy = goals[goal_index]
    dx, dy = gx - x, gy - y
    distance = math.hypot(dx, dy)                    # how far away
    angle_error = wrap(math.atan2(dy, dx) - theta)   # how much to turn

    if distance < REACHED:
        tx, ty = true_position()
        err = math.hypot(x - tx, y - ty) * 100
        lap = goal_index // len(corners) + 1
        print(f"Lap {lap} corner ({gx:.1f},{gy:.1f}) | thinks ({x:+.3f},{y:+.3f}) "
              f"really ({tx:+.3f},{ty:+.3f}) | error {err:.1f} cm")
        goal_index += 1
        if goal_index == len(goals):
            print(f"Done. Final odometry error after {LAPS} laps: {err:.1f} cm")
            log.flush()
        continue

    # forward speed: slow down near the goal; don't drive forward while
    # facing the wrong way (cos < 0) - turn on the spot first
    v = min(KV * distance, V_MAX) * max(0.0, math.cos(angle_error))
    w = KW * angle_error

    # (forward speed, turn rate) -> wheel speeds
    left_speed = clamp((v - w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL)
    right_speed = clamp((v + w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL)
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)
    
    

log.close()
