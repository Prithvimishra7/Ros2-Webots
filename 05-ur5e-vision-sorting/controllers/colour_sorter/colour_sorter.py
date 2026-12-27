"""
UR5e Vision-Guided Colour Sorting - Webots R2025a (Project 5)

Blocks no longer arrive at one fixed spot: they ride in at different
positions across the conveyor belt. The wrist camera finds each block and
the arm lines itself up over it before picking (visual servoing).

Steps:
1. Detect a red, green or blue block and wait until it is still.
2. CALIBRATE (first block only): learn how the block moves in the image
   when the arm moves, and where it appears when the arm is lined up.
3. SERVO: nudge the arm until the block sits at that "lined up" pixel.
4. Pick at the position the camera found, carry it to the matching crate.

Requires: numpy
"""

from controller import Robot
import numpy as np
import math

TIME_STEP = 32

# ---------------- POSITION SETTINGS ----------------

PICK = (0.55, 0.02)      # NOMINAL pick spot: centre of the belt at the stopper.
                         # The camera now corrects from here.

BLOCK_Z = 0.30
GRIP_OFFSET = 0.24
HOVER_HEIGHT = 0.25      # was 0.15: higher camera = wider view of the belt

CRATES = {
    "red": (0.0, 0.6),
    "green": (-0.6, 0.0),
    "blue": (0.0, -0.6),
}

CARRY_Z = 0.58

# ---------------- GRIPPER SETTINGS ----------------

GRIP_CLOSED = 0.9
FINGER_SPEED = 1.5        # rad/s - gentle; full speed slams the block away
MAX_TRIES = 3             # grab attempts per block
RETRY_LOWER = 0.01        # each retry goes 1 cm lower

GRIP_TIME = 1.0
DROP_TIME = 0.6

WRIST_3 = 0.0

# ---------------- CAMERA SETTINGS ----------------

MIN_PIXELS = 40

ROI_X = (8, 58)           # was (14, 46): wider, because the block can be off-centre
ROI_Y = (2, 42)           # but stop at row 42: below it, the camera sees the red crate

STILL_TIME = 0.5

# ---------------- VISUAL SERVOING (NEW) ----------------

# Filled in automatically by calibrate() on the first block.
# After one run you can paste the printed values here to skip calibration.
TARGET_PIXEL = None       # where the block appears when the arm is lined up
J = None                  # image Jacobian: pixels moved per metre of arm motion

CAL_STEP = 0.04           # move 4 cm in x and in y while calibrating
SERVO_TOL = 2.0           # "lined up" when the block is within 2 pixels (~1 cm)
MAX_SERVO_STEPS = 6       # give up after this many corrections
MAX_STEP = 0.05           # never correct more than 5 cm in one step
ACROSS_TOL = 3.0          # px: more error than this across the belt = not on the belt
MAX_OFFSET = 0.12         # m: blocks can be at most 12 cm from the belt centre

# ---------------- MOVEMENT SETTINGS ----------------

SPEED = 2.0               # normal arm speed
SLOW_SPEED = 0.5          # final approach and first part of the lift
APPROACH = 0.05           # slow down for the last 5 cm above the block

# ---------------- UR5e GEOMETRY ----------------

A2 = 0.425
A3 = 0.3922

WRIST_X = 0.0995
SHOULDER_Z = 0.6724
LATERAL = 0.134


def ik(x, y, z):

    r = math.sqrt(max(
        x*x + y*y - LATERAL*LATERAL,
        1e-6
    ))

    pan = (
        math.atan2(y, x)
        - math.atan2(LATERAL, r)
    )

    px = r - WRIST_X
    py = SHOULDER_Z - z

    d = (
        px*px + py*py - A2*A2 - A3*A3
    ) / (2*A2*A3)

    d = max(-1.0, min(1.0, d))

    elbow = math.acos(d)

    lift = (
        math.atan2(py, px)
        - math.atan2(
            A3 * math.sin(elbow),
            A2 + A3 * math.cos(elbow)
        )
    )

    wrist1 = -(lift + elbow) - math.pi/2

    return [
        pan,
        lift,
        elbow,
        wrist1,
        -math.pi/2,
        WRIST_3
    ]


# ---------------- ROBOT INITIALIZATION ----------------

robot = Robot()

joint_names = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint"
]

motors = []
sensors = []

for name in joint_names:

    motor = robot.getDevice(name)
    sensor = robot.getDevice(name + "_sensor")

    motor.setVelocity(SPEED)
    sensor.enable(TIME_STEP)

    motors.append(motor)
    sensors.append(sensor)


# ---------------- GRIPPER INITIALIZATION ----------------

finger_names = [
    "finger_1_joint_1",
    "finger_2_joint_1",
    "finger_middle_joint_1"
]

fingers = []
finger_sensors = []

for name in finger_names:

    finger = robot.getDevice(name)
    finger.setVelocity(FINGER_SPEED)

    finger_sensor = robot.getDevice(name + "_sensor")
    finger_sensor.enable(TIME_STEP)

    fingers.append(finger)
    finger_sensors.append(finger_sensor)


# ---------------- CAMERA INITIALIZATION ----------------

camera = robot.getDevice("camera")
camera.enable(TIME_STEP)

W = camera.getWidth()
H = camera.getHeight()


# ---------------- HELPER FUNCTIONS ----------------

def wait(seconds):

    end = robot.getTime() + seconds

    while robot.step(TIME_STEP) != -1:

        if robot.getTime() >= end:
            break


def move_to(x, y, z, timeout=8.0):

    target = ik(x, y, z)

    for motor, angle in zip(motors, target):
        motor.setPosition(angle)

    end = robot.getTime() + timeout

    while robot.step(TIME_STEP) != -1:

        errors = [
            abs(sensor.getValue() - angle)
            for sensor, angle in zip(sensors, target)
        ]

        if max(errors) < 0.025:
            return True

        if robot.getTime() > end:
            print("Movement timeout:", x, y, z)
            return False

    return False


def set_speed(speed):

    for motor in motors:
        motor.setVelocity(speed)


def finger_angles():

    return [s.getValue() for s in finger_sensors]


def close_and_settle(timeout=2.0):
    """Close the fingers and wait until they stop moving
    (they stop early when they press on the block)."""

    gripper(True)

    end = robot.getTime() + timeout
    last = finger_angles()
    still_steps = 0

    while robot.step(TIME_STEP) != -1:

        now = finger_angles()
        moved = max(abs(a - b) for a, b in zip(now, last))
        last = now

        still_steps = still_steps + 1 if moved < 0.001 else 0

        if still_steps >= 5 or robot.getTime() > end:
            break

    wait(0.2)   # let the grip force build up


def holding_block():
    """Empty hand: every finger reaches the closed target.
    Holding: at least TWO fingers are stopped early by the block
    (one finger alone is not a safe grip: the block slips during carrying).
    A finger bent backwards (below 0) means it hit something else."""

    angles = finger_angles()
    print("  finger angles:", [round(a, 3) for a in angles])

    if min(angles) < 0.0:
        return False

    return sum(a < GRIP_CLOSED - 0.03 for a in angles) >= 2   # at least 2 fingers touching


def gripper(close):

    for finger in fingers:

        if close:
            target = GRIP_CLOSED
        else:
            target = finger.getMinPosition()

        finger.setPosition(target)


def look():
    """Colour, pixel count and centre (in full-image pixels) of the block."""

    image = camera.getImage()

    if image is None:
        return None, 0, None

    img = np.frombuffer(
        image, dtype=np.uint8
    ).reshape((H, W, 4))

    # Webots camera image channels: BGRA
    roi = img[
        ROI_Y[0]:ROI_Y[1],
        ROI_X[0]:ROI_X[1]
    ]

    b = roi[:, :, 0].astype(int)
    g = roi[:, :, 1].astype(int)
    r = roi[:, :, 2].astype(int)

    masks = {
        "red": (r > 100) & (r > g + 50) & (r > b + 50),
        "green": (g > 100) & (g > r + 50) & (g > b + 50),
        "blue": (b > 100) & (b > r + 50) & (b > g + 50),
    }

    best = max(masks, key=lambda c: masks[c].sum())

    count = int(masks[best].sum())

    if count < MIN_PIXELS:
        return None, 0, None

    ys, xs = np.nonzero(masks[best])

    # NEW: add the ROI offset, so the centre is in full-image pixels
    centre = (
        float(xs.mean()) + ROI_X[0],
        float(ys.mean()) + ROI_Y[0]
    )

    return best, count, centre


COLOUR_RULES = {
    "red": lambda r, g, b: (r > 100) & (r > g + 50) & (r > b + 50),
    "green": lambda r, g, b: (g > 100) & (g > r + 50) & (g > b + 50),
    "blue": lambda r, g, b: (b > 100) & (b > r + 50) & (b > g + 50),
}


def blobs(mask):
    """Split a True/False mask into separate blobs (one per block).
    Returns a list of (pixel count, centre x, centre y), in ROI pixels."""

    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    found = []

    for sy, sx in zip(*np.nonzero(mask)):
        if seen[sy, sx]:
            continue
        stack = [(sy, sx)]                  # flood-fill one blob
        seen[sy, sx] = True
        xs, ys = [], []
        while stack:
            y, x = stack.pop()
            xs.append(x)
            ys.append(y)
            for ny, nx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        found.append((len(xs), float(np.mean(xs)), float(np.mean(ys))))

    return found


def find_block(colour, near=None):
    """Centre (full-image pixels) of ONE block of this colour.
    With several blocks in view: the one nearest 'near', else the biggest."""

    image = camera.getImage()
    if image is None:
        return None

    img = np.frombuffer(image, dtype=np.uint8).reshape((H, W, 4))
    roi = img[ROI_Y[0]:ROI_Y[1], ROI_X[0]:ROI_X[1]]
    b = roi[:, :, 0].astype(int)
    g = roi[:, :, 1].astype(int)
    r = roi[:, :, 2].astype(int)

    found = [f for f in blobs(COLOUR_RULES[colour](r, g, b)) if f[0] >= MIN_PIXELS]
    if not found:
        return None

    centres = [np.array([fx + ROI_X[0], fy + ROI_Y[0]]) for _, fx, fy in found]

    if near is None:
        biggest = max(range(len(found)), key=lambda i: found[i][0])
        return centres[biggest]

    return min(centres, key=lambda c: np.linalg.norm(c - near))


def look_after_moving(colour, near=None):
    """Let the arm settle, then find the SAME block again (or None if lost)."""

    wait(0.3)
    return find_block(colour, near)


# ---------------- BLOCK DETECTION ----------------

def block_is_still():

    colour, _, centre = look()

    if colour is None:
        return None

    end = robot.getTime() + STILL_TIME

    while robot.step(TIME_STEP) != -1:

        if robot.getTime() >= end:
            return colour

        colour2, _, centre2 = look()

        if colour2 is None:
            return None

        if colour2 != colour:
            return None

        if (
            abs(centre2[0] - centre[0]) > 0.5
            or
            abs(centre2[1] - centre[1]) > 0.5
        ):
            return None

    return None


# ---------------- CALIBRATION (NEW) ----------------

def calibrate(colour):
    """Run on the first block, which arrives centred at PICK.

    1. Arm lined up over PICK -> the block's pixel there is TARGET_PIXEL.
    2. Move the arm 4 cm in x, see how far the block moves in the image.
    3. Move the arm 4 cm in y, same again.
    Those two pixel shifts per metre form J, the image Jacobian.
    """
    global TARGET_PIXEL, J

    print("Calibrating the camera on the first block...")
    hx, hy = PICK

    c0 = look_after_moving(colour)
    if c0 is None:
        print("  Calibration failed: no block under the camera.")
        return False

    move_to(hx + CAL_STEP, hy, hover_z)
    cx = look_after_moving(colour, near=c0)      # follow the SAME block
    move_to(hx, hy + CAL_STEP, hover_z)
    cy = look_after_moving(colour, near=c0)
    move_to(hx, hy, hover_z)

    print(f"  pixels: lined up {np.round(c0, 1)}, after +x {np.round(cx, 1) if cx is not None else None}, "
          f"after +y {np.round(cy, 1) if cy is not None else None}")

    if cx is None or cy is None:
        print("  Calibration failed: lost the block while moving.")
        return False

    new_J = np.column_stack([(cx - c0) / CAL_STEP, (cy - c0) / CAL_STEP])

    # sanity check: 1 cm of arm motion should move the block 0.5 to 10 px,
    # and the x and y directions must not point the same way
    per_cm = np.linalg.norm(new_J, axis=0) / 100
    if per_cm.min() < 0.5 or per_cm.max() > 10 or abs(np.linalg.det(new_J)) < 1e3:
        print(f"  Calibration looks wrong (px per cm: {np.round(per_cm, 2)}). Will retry.")
        return False

    TARGET_PIXEL = c0
    J = new_J

    print("  Calibration done. Paste these into the settings to skip it next time:")
    print(f"  TARGET_PIXEL = np.array([{c0[0]:.2f}, {c0[1]:.2f}])")
    print(f"  J = np.array([[{J[0, 0]:.1f}, {J[0, 1]:.1f}], [{J[1, 0]:.1f}, {J[1, 1]:.1f}]])")
    print(f"  (moving the arm 1 cm shifts the block by about "
          f"{np.linalg.norm(J[:, 0]) / 100:.1f} px)")
    return True


# ---------------- VISUAL SERVOING (NEW) ----------------

def servo_to_block(colour, start=None):
    """Slide the arm ALONG THE BELT (x) until the block sits at TARGET_PIXEL.

    The stopper already fixes the block's y, so only x needs finding.
    J[:, 0] tells how the block moves in the image when the arm moves in x.
    Any error NOT along that direction means the block isn't at the stopper
    (e.g. it fell off the belt), so it is ignored.
    Returns the (x, y) where the arm is lined up, or None."""

    x, y = start if start is not None else PICK
    jx = J[:, 0]                                    # pixels per metre of x motion
    centre = None

    for step in range(1, MAX_SERVO_STEPS + 1):

        centre = look_after_moving(colour, near=centre)   # track the same block
        if centre is None:
            print("  Servo: lost the block")
            return None

        error = TARGET_PIXEL - centre                   # pixels still to go

        # split the error: the part along the belt, and the part across it
        along = error @ jx / (jx @ jx)                  # metres to move in x
        across = np.linalg.norm(error - jx * along)     # pixels the x motion can't fix

        if across > ACROSS_TOL:
            print(f"  Servo: block is {across:.1f} px off the stopper line "
                  "(not on the belt?) - ignoring it")
            wait(1.0)
            return None

        if np.linalg.norm(error) < SERVO_TOL:
            print(f"  Servo step {step}: error {np.linalg.norm(error):.1f} px -> lined up "
                  f"at x = {x:.3f} ({(x - PICK[0]) * 100:+.1f} cm from belt centre)")
            return x, y

        move = max(-MAX_STEP, min(MAX_STEP, along))     # never jump too far
        print(f"  Servo step {step}: pixel error ({error[0]:+.1f}, {error[1]:+.1f}) "
              f"-> move arm {move * 100:+.1f} cm along the belt")

        x += move
        if abs(x - PICK[0]) > MAX_OFFSET:
            print("  Servo: that would be off the belt - giving up")
            return None

        move_to(x, y, hover_z)
        centre = centre + jx * move                     # where we expect it now

    if np.linalg.norm(error) < 2 * SERVO_TOL:
        print("  Servo: close enough, picking here")
        return x, y

    print("  Servo: did not converge")
    return None

# ---------------- PICKING SEQUENCE ----------------

hover_z = BLOCK_Z + GRIP_OFFSET + HOVER_HEIGHT
grip_z = BLOCK_Z + GRIP_OFFSET

sorted_count = {
    "red": 0,
    "green": 0,
    "blue": 0
}


def move_straight(x, y, z_from, z_to, step=0.02):
    """Go up or down in small 2 cm steps, so the gripper moves in a straight
    vertical line instead of swinging sideways in a big arc."""

    n = max(1, int(abs(z_to - z_from) / step))
    for i in range(1, n + 1):
        if not move_to(x, y, z_from + (z_to - z_from) * i / n):
            return False
    return True


def pick_block(colour, px, py):
    """Same as before, but at (px, py) found by the camera, not a fixed spot."""

    for attempt in range(1, MAX_TRIES + 1):

        z = grip_z - RETRY_LOWER * (attempt - 1)

        print(f"Attempt {attempt}: moving above block")
        set_speed(SPEED)
        gripper(False)

        if not move_to(px, py, hover_z):
            return False

        # NEW: after a miss the block may have been nudged, so look again
        if attempt > 1:
            found = servo_to_block(colour, start=(px, py))
            if found is None:
                return False
            px, py = found

        # Make sure THIS colour's block is still there before going down
        if find_block(colour) is None:
            print("  Block is no longer under the camera")
            return False

        # Fast to just above the block, then slow for the last few cm
        if not move_straight(px, py, hover_z, z + APPROACH):   # NEW: straight down
            return False

        set_speed(SLOW_SPEED)

        if not move_to(px, py, z):
            set_speed(SPEED)
            return False

        wait(0.3)                       # let the arm stop shaking

        print("  Closing gripper")
        close_and_settle()

        if holding_block():

            print("  Block gripped, lifting")
            move_straight(px, py, z, z + APPROACH, step=0.01)   # slow, straight first lift
            set_speed(SPEED)

            if not move_straight(px, py, z + APPROACH, grip_z + 0.15):   # straight up
                gripper(False)
                return False

            if not holding_block():
                print("  Block slipped while lifting")
                gripper(False)
                continue

            return True

        print("  Missed - opening and trying again")
        gripper(False)
        wait(0.5)
        move_straight(px, py, z, hover_z)   # NEW: straight back up, don't swing into the block
        set_speed(SPEED)

    return False

# ---------------- DROPPING SEQUENCE ----------------

def drop_block(colour):

    cx, cy = CRATES[colour]

    print("Moving to", colour, "crate")

    if not move_to(cx, cy, CARRY_Z):
        return False

    wait(0.3)

    print("Opening gripper")

    gripper(False)

    wait(DROP_TIME)

    return True


# ---------------- MAIN PROGRAM ----------------

print("UR5e Vision-Guided Colour Sorting Started")

gripper(False)

wait(0.5)

move_to(PICK[0], PICK[1], hover_z)

print("Waiting for blocks...")


while robot.step(TIME_STEP) != -1:

    colour = block_is_still()

    if colour is None:
        continue

    _, count, _ = look()
    centre = find_block(colour)                   # one block, not an average of all
    if centre is None:
        continue

    print(f"Detected: {colour.upper()}  Pixels: {count}  "
          f"Centre: ({centre[0]:.1f}, {centre[1]:.1f})")

    # NEW: calibrate once, on the first (centred) block
    if TARGET_PIXEL is None:
        if not calibrate(colour):
            continue

    # NEW: line the arm up with the block using the camera
    found = servo_to_block(colour)

    if found is None:
        move_to(PICK[0], PICK[1], hover_z)
        continue

    success = pick_block(colour, *found)

    if not success:
        print("Picking failed. Returning to waiting position.")
        gripper(False)
        move_to(PICK[0], PICK[1], hover_z)
        continue

    success = drop_block(colour)

    if not success:
        print("Drop movement failed.")
        continue

    sorted_count[colour] += 1

    print("Sorted count:", sorted_count)

    print("Returning to pick position")

    move_to(PICK[0], PICK[1], hover_z)

    wait(0.5)