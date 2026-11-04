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
        self.publisher = self.create_publisher(Twist, '/sim/cmd_vel', 10)
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.receive, 10)
        # Wall time is intentional: stale commands expire even while Gazebo is paused.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.publish, clock=self.wall_clock)

    def receive(self, message):
        if not all(math.isfinite(v) for v in (message.linear.x, message.angular.z)):
            self.command = Twist()
            self.received_at = -math.inf
            return
        self.command = Twist()
        self.command.linear.x = message.linear.x
        self.command.angular.z = message.angular.z
        self.received_at = time.monotonic()

    def publish(self):
        active = time.monotonic() - self.received_at <= self.timeout
        self.publisher.publish(self.command if active else Twist())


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
