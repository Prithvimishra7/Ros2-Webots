"""Webots driver plugin for Prithvi's 4-DOF robot arm (no ros2_control needed).

- Listens on /arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory)
  and plays the trajectory by moving the Webots motors.
- Publishes /joint_states (sensor_msgs/JointState) from the position sensors.
"""
import math

import rclpy
from builtin_interfaces.msg import Time
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

JOINTS = ['base_joint', 'shoulder_joint', 'elbow_joint', 'gripper_joint']


class ArmDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        step = int(self.robot.getBasicTimeStep())
        self.motors, self.sensors = {}, {}
        for j in JOINTS:
            self.motors[j] = self.robot.getDevice(j)
            self.motors[j].enableTorqueFeedback(step)
            sensor = self.robot.getDevice(j + '_sensor')
            sensor.enable(step)
            self.sensors[j] = sensor

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node('arm_driver')
        self.node.create_subscription(
            JointTrajectory, '/arm_controller/joint_trajectory', self.on_trajectory, 10)
        self.pub = self.node.create_publisher(JointState, '/joint_states', 10)
        self.traj = None
        self.last_log = -1
        get = getattr(self.robot, 'getFromDef', None)
        self.fj = get('FIXED_JAW') if get else None
        self.cube = get('CUBE') if get else None
        self.node.get_logger().info('Arm driver ready: send trajectories to /arm_controller/joint_trajectory')

    def current(self, name):
        v = self.sensors[name].getValue() if name in self.sensors else 0.0
        return 0.0 if math.isnan(v) else v

    def on_trajectory(self, msg):
        names = list(msg.joint_names)
        points = [(0.0, [self.current(n) for n in names])]
        for p in msg.points:
            t = p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
            points.append((t, list(p.positions)))
        self.traj = (names, points, self.robot.getTime())
        self.node.get_logger().info(f'Playing trajectory: {len(msg.points)} points, {points[-1][0]:.1f} s')

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        if self.traj:
            names, points, t0 = self.traj
            t = self.robot.getTime() - t0
            if t >= points[-1][0]:
                target = points[-1][1]
                self.traj = None
            else:
                target = points[-1][1]
                for (ta, pa), (tb, pb) in zip(points, points[1:]):
                    if ta <= t <= tb:
                        a = (t - ta) / (tb - ta) if tb > ta else 1.0
                        target = [x + (y - x) * a for x, y in zip(pa, pb)]
                        break
            for n, v in zip(names, target):
                if n in self.motors:
                    self.motors[n].setPosition(v)

        now = self.robot.getTime()
        if self.traj and self.fj is not None and int(now * 2) != self.last_log:
            self.last_log = int(now * 2)
            t = now - self.traj[2]
            ang = ' '.join(f'{math.degrees(self.current(j)):6.1f}' for j in JOINTS)
            fp = ' '.join(f'{v*1000:7.1f}' for v in self.fj.getPosition())
            cp = ' '.join(f'{v*1000:7.1f}' for v in self.cube.getPosition()) if self.cube else '-'
            tq = ' '.join(f'{abs(self.motors[j].getTorqueFeedback()) * 10.197:5.2f}' for j in JOINTS)
            self.node.get_logger().info(f'MEASURE t={t:5.1f} joints[{ang}] torque_kgcm[{tq}] jaw_mm[{fp}] cube_mm[{cp}]')
        js = JointState()
        js.header.stamp = Time(sec=int(now), nanosec=int((now % 1) * 1e9))
        js.name = JOINTS
        js.position = [self.current(j) for j in JOINTS]
        self.pub.publish(js)
