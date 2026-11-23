#!/usr/bin/env python3
"""Stop the simulated robot when the upstream command stream disappears."""
import math
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


class CommandWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_vel_watchdog')
        self.timeout = float(self.declare_parameter('timeout', 0.5).value)
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('timeout must be a finite positive number')
        self.command = Twist()
        self.received_at = -math.inf
        self.navigation = Twist()
        self.navigation_at = -math.inf
        self.publisher = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.receive, 10)
        self.navigation_subscription = self.create_subscription(
            Twist, '/navigation/cmd_vel_guarded', self.receive_navigation, 10)
        # Wall time is intentional: stale commands expire even while Gazebo is paused.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish, clock=self.wall_clock)

    def receive(self, message):
        self.command = self.checked_command(message)
        self.received_at = time.monotonic()

    def receive_navigation(self, message):
        self.navigation = self.checked_command(message)
        self.navigation_at = time.monotonic()

    @staticmethod
    def checked_command(message):
        command = Twist()
        if all(math.isfinite(v) for v in (message.linear.x, message.angular.z)):
            command.linear.x = message.linear.x
            command.angular.z = message.angular.z
        return command

    def publish(self):
        now = time.monotonic()
        command = Twist()
        if now - self.received_at <= self.timeout:
            command = self.command
        elif now - self.navigation_at <= self.timeout:
            command = self.navigation
        self.publisher.publish(command)


def main():
    rclpy.init()
    node = CommandWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
