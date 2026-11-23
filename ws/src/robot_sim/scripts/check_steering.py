#!/usr/bin/env python3
"""Measure stationary steering response with the normal Ackermann angle ramp."""
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from ackermann_actuation import Actuation, Limits, steering_angles


def response_metrics(samples, start, target, tolerance):
    """Return settling time, peak overshoot, and worst error in the last 0.5 s."""
    errors = [max(abs(a - b) for a, b in zip(actual, target)) for _, actual in samples]
    last_outside = max((i for i, error in enumerate(errors) if error > tolerance), default=-1)
    tail_start = samples[-1][0] - 0.5
    settling = math.inf
    if last_outside + 1 < len(samples) and samples[last_outside + 1][0] <= tail_start:
        settling = samples[last_outside + 1][0]
    overshoot = max(
        (math.copysign(1, end - begin) * (angle - end)
         for _, actual in samples for angle, begin, end in zip(actual, start, target)
         if abs(end - begin) > 1e-6),
        default=0.0,
    )
    final_error = max(error for (elapsed, _), error in zip(samples, errors) if elapsed >= tail_start)
    return settling, max(0.0, overshoot), final_error


class SteeringCheck(Node):
    def __init__(self):
        super().__init__('independent_ackermann')
        defaults = Limits()
        limits = Limits(**{name: self.declare_parameter(name, value).value
                           for name, value in vars(defaults).items()})
        self.ramp = Actuation(limits)
        self.period = self.declare_parameter('control_period', 0.02).value
        self.feedback = None
        self.position = None
        self.owns_commands = False
        self.joints = self.create_subscription(
            JointState, '/joint_states', self.receive_joints, qos_profile_sensor_data)
        self.truth = self.create_subscription(
            Odometry, '/sim/ground_truth', self.receive_truth, qos_profile_sensor_data)
        topics = ('front_left_angle', 'front_right_angle', 'rear_left_speed', 'rear_right_speed')
        self.actuators = [self.create_publisher(Float64, '/chassis/' + name, 10) for name in topics]

    def receive_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        names = ('front_left_steering_joint', 'front_right_steering_joint')
        if all(name in positions and math.isfinite(positions[name]) for name in names):
            stamp = msg.header.stamp
            self.feedback = (stamp.sec + stamp.nanosec * 1e-9, tuple(positions[name] for name in names))

    def receive_truth(self, msg):
        position = msg.pose.pose.position
        self.position = (position.x, position.y)

    def send(self, angles):
        for publisher, value in zip(self.actuators, (*angles, 0.0, 0.0)):
            publisher.publish(Float64(data=value))

    def wait_ready(self):
        deadline = time.monotonic() + 30
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if any(self.count_publishers(pub.topic_name) > 1 for pub in self.actuators):
                raise RuntimeError('Another node is publishing actuator commands')
            if (self.feedback and self.feedback[0] >= 1.0 and self.position
                    and all(pub.get_subscription_count() for pub in self.actuators)):
                self.owns_commands = True
                return
        raise RuntimeError('Timed out waiting for Gazebo joint feedback and actuator bridge')

    def hold(self, target, duration, origin):
        start, _ = self.feedback
        previous = start - self.period
        deadline = time.monotonic() + 45
        samples = []
        drift = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            stamp, actual = self.feedback
            if stamp - previous >= self.period:
                self.ramp.move_steering(target, min(stamp - previous, 0.1))
                self.send(self.ramp.angles)
                previous = stamp
                samples.append((stamp - start, actual))
                drift = max(drift, math.dist(origin, self.position))
                if stamp - start >= duration:
                    return samples, drift
            rclpy.spin_once(self, timeout_sec=0.02)
        raise RuntimeError('Simulation stopped before steering samples were complete')

    def run(self):
        self.wait_ready()
        origin = self.position
        center = (0.0, 0.0)
        self.hold(center, 1.0, origin)
        small = math.tan(math.radians(5)) / self.ramp.limits.wheelbase
        large = 1 / self.ramp.limits.minimum_turning_radius
        stages = [
            ('small left', small, 1.0), ('small right', -small, 1.0),
            ('center', 0.0, 1.0), ('full left', large, 2.0),
            ('full right', -large, 2.5), ('return to center', 0.0, 2.0),
        ]
        passed = True
        for label, curvature, allowed_time in stages:
            target = steering_angles(curvature, self.ramp.limits)
            _, actual_start = self.feedback
            samples, drift = self.hold(target, 3.5, origin)
            settling, overshoot, error = response_metrics(
                samples, actual_start, target, self.ramp.limits.steering_tolerance)
            ok = (settling <= allowed_time and math.degrees(overshoot) <= 2.0
                  and math.degrees(error) <= 1.5 and drift <= 0.05)
            passed &= ok
            print(f'{"PASS" if ok else "FAIL"} {label}: '
                  f'target L/R={math.degrees(target[0]):.1f}/{math.degrees(target[1]):.1f} deg, '
                  f'settling={settling:.2f} s, overshoot={math.degrees(overshoot):.2f} deg, '
                  f'tail error={math.degrees(error):.2f} deg, drift={drift:.3f} m',
                  flush=True)
        return passed


def main():
    rclpy.init()
    node = SteeringCheck()
    try:
        if not node.run():
            raise SystemExit(1)
    finally:
        if rclpy.ok() and node.owns_commands:
            node.send((0.0, 0.0))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
