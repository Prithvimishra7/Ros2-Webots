"""
Project 3: go-to-goal with obstacle avoidance (e-puck, Webots R2025a).

The robot listens to two "voices" and blends them into one direction:
  - GOAL voice:     "the goal is that way"            (pulls toward the goal)
  - OBSTACLE voice: "something is close on my left!"  (pushes away from it)
Far from obstacles the goal voice wins; close to an obstacle the push wins.
This is the potential-field idea.

Position comes from odometry (Project 2). The supervisor is used only once,
to tell the robot where it starts.
"""
from controller import Supervisor
import math

robot = Supervisor()
timestep = int(robot.getBasicTimeStep())

# ---------------- robot size ----------------
R = 0.0205          # wheel radius (m)
L = 0.052           # distance between wheels (m)
MAX_WHEEL = 6.28    # rad/s

# ---------------- goal ----------------
GOAL = (0.7, 0.7)   # the red disc (m)
REACHED = 0.02      # stop within 2 cm

# ---------------- driving ----------------
V_MAX = 0.08        # max forward speed (m/s)
KV = 1.0            # slow down near the goal: v <= KV * distance
KW = 3.0            # turning gain

# ---------------- obstacle sensing ----------------
K_PUSH = 2.5        # how strongly obstacles push (try 1.0 and 5.0)
SENSE_MIN = 80      # sensor value below this = nothing there (~6 cm)
SENSE_MAX = 600     # sensor value at/above this = very close (~1.5 cm)

# direction each sensor looks, in radians (0 = straight ahead, + = left)
SENSOR_ANGLES = [-0.30, -0.80, -1.57, -2.64, 2.64, 1.57, 0.80, 0.30]
#                 ps0    ps1    ps2    ps3   ps4   ps5   ps6   ps7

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

sensors = []
for i in range(8):
    s = robot.getDevice(f"ps{i}")
    s.enable(timestep)
    sensors.append(s)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# ---------------- starting pose ----------------
robot.step(timestep)
prev_left = left_enc.getValue()
prev_right = right_enc.getValue()

# tell the robot where it starts (read once from the simulator)
x, y, _ = robot.getSelf().getPosition()
o = robot.getSelf().getOrientation()
theta = math.atan2(o[3], o[0])

print(f"Start ({x:.2f}, {y:.2f}) -> goal {GOAL}")
reached = False
step = 0

while robot.step(timestep) != -1:
    # ======== 1. ODOMETRY: where am I? (same as Project 2) ========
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

    # ======== 2. GOAL VOICE: which way is the goal? ========
    dx, dy = GOAL[0] - x, GOAL[1] - y
    distance = math.hypot(dx, dy)

    if distance < REACHED:
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)
        if not reached:
            tx, ty, _ = robot.getSelf().getPosition()
            print(f"Goal reached in {robot.getTime():.1f} s "
                  f"(really at {tx:.2f}, {ty:.2f})")
            reached = True
        continue

    angle_to_goal = wrap(math.atan2(dy, dx) - theta)   # in the robot's view
    goal_x = math.cos(angle_to_goal)                   # arrow toward goal
    goal_y = math.sin(angle_to_goal)                   # (length 1)

    # ======== 3. OBSTACLE VOICE: push away from anything close ========
    push_x, push_y = 0.0, 0.0
    danger = 0.0
    for sensor, a in zip(sensors, SENSOR_ANGLES):
        # 0 = nothing seen, 1 = very close
        strength = clamp((sensor.getValue() - SENSE_MIN) / (SENSE_MAX - SENSE_MIN), 0, 1)
        push_x -= strength * math.cos(a)   # push the OPPOSITE way
        push_y -= strength * math.sin(a)   # from where the sensor looks
        danger = max(danger, strength)

    # ======== 4. BLEND the two voices into one direction ========
    dir_x = goal_x + K_PUSH * push_x
    dir_y = goal_y + K_PUSH * push_y

    # tie-break: pushed straight back with no side preference -> pick left
    if dir_x < 0 and abs(dir_y) < 0.2:
        dir_y = 0.5

    heading = math.atan2(dir_y, dir_x)    # which way to go (0 = ahead)

    # ======== 5. DRIVE (same wheel maths as Project 2) ========
    w = KW * heading
    v = V_MAX * max(0.0, math.cos(heading))   # turn first if facing away
    v *= (1 - 0.7 * danger)                   # slow down near obstacles
    v = min(v, KV * distance)                 # slow down near the goal

    left_speed = clamp((v - w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL)
    right_speed = clamp((v + w * L / 2) / R, -MAX_WHEEL, MAX_WHEEL)
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    # status every second
    step += 1
    if step % (1000 // timestep) == 0:
        print(f"t={robot.getTime():5.1f}s  to goal {distance:.2f} m  "
              f"danger {danger:.2f}")
