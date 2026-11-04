#!/usr/bin/env python3
"""Check RGB-D/TF/joints; --drive also checks motion when there is clear space."""
import argparse
import math
import struct
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformListener


def stamp(message):
    value = message.header.stamp
    return value.sec * 1_000_000_000 + value.nanosec


def yaw(pose):
    q = pose.orientation
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class SimulationCheck(Node):
    def __init__(self):
        super().__init__('robot_sim_check')
        self.latest = {}
        self.stamps = {key: set() for key in ('rgb', 'depth')}
        self.subscriptions_keep = []
        self.sim_time = None
        for key, topic, msg_type in (
            ('rgb', '/camera/color/image_raw', Image),
            ('depth', '/camera/depth/image_raw', Image),
            ('info', '/camera/color/camera_info', CameraInfo),
            ('depth_info', '/camera/depth/camera_info', CameraInfo),
            ('joints', '/joint_states', JointState),
            ('truth', '/sim/ground_truth', Odometry),
        ):
            self.subscriptions_keep.append(self.create_subscription(
                msg_type, topic, lambda msg, key=key: self.store(key, msg), qos_profile_sensor_data))
        self.subscriptions_keep.append(self.create_subscription(
            Clock, '/clock', self.clock_received, qos_profile_sensor_data))
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)

    def store(self, key, message):
        self.latest[key] = message
        if key in self.stamps:
            self.stamps[key].add(stamp(message))
            if len(self.stamps[key]) > 100:
                self.stamps[key].remove(min(self.stamps[key]))

    def clock_received(self, message):
        self.sim_time = message.clock.sec + message.clock.nanosec * 1e-9

    def wait_ready(self, timeout):
        deadline = time.monotonic() + timeout
        required = {'rgb', 'depth', 'info', 'depth_info', 'joints', 'truth'}
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if required <= self.latest.keys() and self.sim_time is not None and self.sim_time > 0:
                if self.stamps['rgb'] & self.stamps['depth'] and self.buffer.can_transform(
                        'base_footprint', 'camera_optical_frame', rclpy.time.Time()):
                    return
        raise RuntimeError(f'Timed out waiting for data/TF/synchronized images; received {sorted(self.latest)}')

    def check_data(self):
        rgb, depth, info = (self.latest[key] for key in ('rgb', 'depth', 'info'))
        assert rgb.encoding == 'rgb8', f'RGB encoding: {rgb.encoding}'
        assert depth.encoding == '32FC1', f'Depth encoding: {depth.encoding}'
        assert (rgb.width, rgb.height) == (depth.width, depth.height) == (info.width, info.height)
        assert len(rgb.data) == rgb.step * rgb.height and len(depth.data) == depth.step * depth.height
        assert info.k[0] > 0 and info.k[4] > 0, 'Missing camera intrinsics'
        assert list(info.k) == list(self.latest['depth_info'].k), 'RGB/depth intrinsics differ'
        for image in (rgb, depth, info, self.latest['depth_info']):
            assert image.header.frame_id == 'camera_optical_frame', image.header.frame_id
        endian = '>' if depth.is_bigendian else '<'
        values = [struct.unpack_from(endian + 'f', depth.data, row*depth.step + col*4)[0]
                  for row in range(0, depth.height, 16) for col in range(0, depth.width, 16)]
        assert any(math.isfinite(v) and 0.01 <= v <= 20 for v in values), 'No valid depth returns'
        expected = {f'{side}_wheel_joint' for side in ('front_left', 'rear_left', 'front_right', 'rear_right')}
        expected.update({'front_left_steering_joint', 'front_right_steering_joint'})
        assert expected <= set(self.latest['joints'].name), 'Missing wheel/steering joint states'
        print(f'PASS: RGB-D {rgb.width}x{rgb.height}, intrinsics, synchronized stamps, optical TF, four wheels and steering')

    def run_segment(self, seconds, linear=0.0, angular=0.0, publish=True):
        started = self.sim_time
        deadline = time.monotonic() + max(30, seconds * 10)
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        while self.sim_time - started < seconds:
            if time.monotonic() > deadline:
                raise RuntimeError('Simulation stopped or is too slow for the motion check')
            if publish:
                self.publisher.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)
        return self.latest['truth'].pose.pose

    def check_motion(self):
        initial_height = self.latest['truth'].pose.pose.position.z
        start = self.latest['truth'].pose.pose
        reverse = self.run_segment(2.0, linear=-0.18)
        dx, dy = reverse.position.x-start.position.x, reverse.position.y-start.position.y
        assert dx*math.cos(yaw(start)) + dy*math.sin(yaw(start)) < -0.15, 'Reverse motion failed'
        self.run_segment(1.0)
        start = self.latest['truth'].pose.pose
        forward = self.run_segment(2.0, linear=0.18)
        dx, dy = forward.position.x-start.position.x, forward.position.y-start.position.y
        assert dx*math.cos(yaw(start)) + dy*math.sin(yaw(start)) > 0.15, 'Forward motion failed'
        self.run_segment(1.0)
        start = self.latest['truth'].pose.pose
        turned = self.run_segment(3.0, linear=0.25, angular=0.025)
        angle = math.atan2(math.sin(yaw(turned)-yaw(start)), math.cos(yaw(turned)-yaw(start)))
        assert angle > 0.04, f'Left curve failed: {angle:.3f} rad'
        # Stop publishing: the watchdog must stop the robot without an explicit zero command.
        settled = self.run_segment(2.0, publish=False)
        stopped = self.run_segment(1.0, publish=False)
        drift = math.hypot(stopped.position.x-settled.position.x, stopped.position.y-settled.position.y)
        rotation = math.atan2(math.sin(yaw(stopped)-yaw(settled)), math.cos(yaw(stopped)-yaw(settled)))
        assert drift < 0.03 and abs(rotation) < 0.05, f'Watchdog stop failed: {drift:.3f} m'
        assert abs(stopped.position.z-initial_height) < 0.08, 'Robot fell or tipped'
        print('PASS: reverse, forward, left curve, command-timeout stop (measured using Gazebo ground truth)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', help='Move robot; allow at least 10 m clear space')
    parser.add_argument('--timeout', type=float, default=40)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = SimulationCheck()
    try:
        node.wait_ready(args.timeout)
        node.check_data()
        if args.drive:
            node.check_motion()
    finally:
        if args.drive and rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
