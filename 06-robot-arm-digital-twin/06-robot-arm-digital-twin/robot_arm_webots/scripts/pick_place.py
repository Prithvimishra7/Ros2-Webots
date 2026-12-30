#!/usr/bin/env python3
"""Send the Fusion pick-and-place motion (or a test pose) to the arm in Webots.

  ros2 run robot_arm_webots pick_place.py            # pick-and-place, once
  ros2 run robot_arm_webots pick_place.py --loop     # repeat forever
  ros2 run robot_arm_webots pick_place.py --stretch  # torque test: arm straight out
  ros2 run robot_arm_webots pick_place.py --home     # all joints to 0
  ros2 run robot_arm_webots pick_place.py --cube     # pick the green bar off the pedestal, drop it in the bin
"""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['base_joint', 'shoulder_joint', 'elbow_joint', 'gripper_joint']
# Same keyframes as the Fusion motion study (degrees), step 0..100
KEYS = {
    'base_joint':     [(0, 0), (20, 45), (65, 45), (80, -45), (100, 0)],
    'shoulder_joint': [(0, 0), (20, 0), (40, -30), (50, -30), (65, 0), (100, 0)],
    'elbow_joint':    [(0, 0), (20, 0), (40, 30), (50, 30), (65, 0), (100, 0)],
    'gripper_joint':  [(0, 20), (20, 20), (40, 20), (50, -23), (80, -23), (90, 20), (100, -23)],
}
SECONDS_PER_STEP = 0.12   # 100 steps = 12 s


def value(keys, step):
    for (s0, v0), (s1, v1) in zip(keys, keys[1:]):
        if s0 <= step <= s1:
            return v0 + (v1 - v0) * (step - s0) / (s1 - s0)
    return keys[-1][1]


def trajectory(mode):
    if mode == 'home':
        return [(2.0, [0, 0, 0, 0])]
    if mode == 'cube':
        # (time s, [base, shoulder, elbow, gripper] in degrees)
        return [
            (2.0,  [15,   0,  0,  20]),   # turn beside the pedestal, open
            (4.0,  [15, -30, 30,  20]),   # drop to cube height (forearm level)
            (6.5,  [45, -30, 30,  20]),   # slide the open jaws around the cube
            (7.0,  [45, -30, 30,  20]),
            (8.0,  [45, -30, 30, -23]),   # close: lower jaw clamps cube to upper jaw
            (9.0,  [45, -30, 30, -23]),
            (10.5, [45, -30, 15, -23]),   # lift off the pedestal
            (13.5, [-45, -30, 15, -23]),  # carry over the bin
            (14.5, [-45, -30, 15, -23]),
            (15.2, [-45, -30, 15,  20]),  # open: cube drops into the bin
            (16.5, [-45, -30, 15,  20]),
            (19.0, [0, 0, 0, 0]),         # home
        ]
    if mode == 'stretch':
        # upper arm and forearm both horizontal: worst case for the shoulder servo
        return [(3.0, [0, 55, -55, 0]), (13.0, [0, 55, -55, 0])]
    steps = sorted({s for k in KEYS.values() for s, _ in k})
    return [(0.5 + s * SECONDS_PER_STEP, [value(KEYS[j], s) for j in JOINTS]) for s in steps]


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place')
        self.pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def send(self, points):
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        for t, deg in points:
            p = JointTrajectoryPoint()
            p.positions = [math.radians(d) for d in deg]
            p.time_from_start = Duration(seconds=t).to_msg()
            msg.points.append(p)
        self.pub.publish(msg)
        self.get_logger().info(f'Sent {len(points)} points, {points[-1][0]:.1f} s')
        return points[-1][0]


def main():
    args = sys.argv[1:]
    mode = 'cube' if '--cube' in args else 'stretch' if '--stretch' in args else 'home' if '--home' in args else 'pick'
    rclpy.init()
    node = PickPlace()
    time.sleep(1.0)  # let the publisher connect
    while True:
        duration = node.send(trajectory(mode))
        time.sleep(duration + 0.5)
        if '--loop' not in args:
            break
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
