#!/usr/bin/env python3
"""Start Nav2 after visual map localization; gate commands on fresh RGB-D odometry."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class NavigationGuard(Node):
    def __init__(self):
        super().__init__('navigation_guard')
        self.radius = float(self.declare_parameter('minimum_turning_radius', 3.0).value)
        self.max_speed = float(self.declare_parameter('max_speed', 1.5).value)
        self.max_reverse_speed = float(self.declare_parameter('max_reverse_speed', 1.5).value)
        if self.radius <= 0 or self.max_speed <= 0 or self.max_reverse_speed <= 0:
            raise ValueError('Turning radius and maximum speed must be positive')
        self.localized = False
        self.matches = 0
        self.active = False
        self.lost = True
        self.last_odom = self.last_cloud = self.last_command = -math.inf
        self.command = Twist()
        self.startup = None
        self.startup_handled = False
        self.state_request = None
        self.last_state_request = -math.inf
        self.state_known = False
        self.last_status = None
        self.last_reason = None
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ready_publisher = self.create_publisher(
            Bool, '/navigation/ready', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status_publisher = self.create_publisher(
            String, '/navigation/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subs = [
            self.create_subscription(PoseWithCovarianceStamped, '/rtabmap/localization_pose', self.pose, 10),
            self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.initial_guess, 10),
            self.create_subscription(OdomInfo, '/rtabmap/odom_info', self.odometry, 10),
            self.create_subscription(PointCloud2, '/camera/cloud', self.cloud, 1),
            self.create_subscription(Twist, '/navigation/cmd_vel', self.receive_command, 10),
        ]
        self.manager = self.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.state_client = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.get_logger().info('Waiting for two confirmed RGB-D map matches before starting Nav2')

    def pose(self, msg):
        variance = [msg.pose.covariance[i] for i in (0, 7, 35)]
        valid = msg.header.frame_id == 'map' and all(math.isfinite(v) and 0 <= v < 0.5 for v in variance)
        self.matches = self.matches + 1 if valid else 0
        if self.matches >= 2 and not self.localized:
            self.localized = True
            self.get_logger().info('Visual localization confirmed; starting Nav2')

    def odometry(self, msg):
        self.last_odom = time.monotonic()
        if msg.lost and self.active and self.localized:
            self.localized = False
            self.matches = 0
            self.command = Twist()
            self.last_command = -math.inf
            self.get_logger().warn('Visual tracking lost; waiting for two new map matches before motion resumes')
        self.lost = msg.lost

    def initial_guess(self, msg):
        self.localized = False
        self.matches = 0
        self.command = Twist()
        self.get_logger().info('Initial pose changed; waiting for visual confirmation again')

    def cloud(self, msg):
        if msg.width * msg.height:
            self.last_cloud = time.monotonic()

    def receive_command(self, msg):
        if not all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.command = Twist()
            self.last_command = -math.inf
            return
        self.command = msg
        self.last_command = time.monotonic()

    def tick(self):
        now = time.monotonic()
        # The RViz panel can also start, pause or reset Nav2; observe its real state.
        if self.state_request is not None and self.state_request.done():
            result = self.state_request.result()
            if result is not None:
                self.active = result.success
                self.state_known = True
            self.state_request = None
        if self.state_request is None and now-self.last_state_request >= 1.0 and self.state_client.service_is_ready():
            self.state_request = self.state_client.call_async(Trigger.Request())
            self.last_state_request = now
        sensors_ready = self.localized and not self.lost and now-self.last_odom < 1.5 and now-self.last_cloud < 2.0
        if sensors_ready and self.state_known and not self.active and self.startup is None and self.manager.service_is_ready():
            self.startup = self.manager.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
        if self.startup is not None and self.startup.done() and not self.startup_handled:
            self.startup_handled = True
            result = self.startup.result()
            if result is not None and result.success:
                self.active = True
            else:
                self.get_logger().error('Nav2 startup request failed; checking lifecycle status (RViz may already have started it)')
        ready = self.active and sensors_ready
        self.ready_publisher.publish(Bool(data=ready))
        if not self.localized:
            reason = 'Waiting for visual map localization'
        elif self.lost or now-self.last_odom >= 1.5:
            reason = 'Waiting for valid RGB-D odometry'
        elif now-self.last_cloud >= 2.0:
            reason = 'Waiting for depth point cloud'
        elif not self.state_known:
            reason = 'Waiting for Nav2 lifecycle status'
        elif not self.active:
            reason = 'Waiting for Nav2 activation'
        else:
            reason = 'READY'
        self.status_publisher.publish(String(data=reason))
        if reason != self.last_reason:
            self.get_logger().info(reason)
            self.last_reason = reason
        if ready != self.last_status:
            self.get_logger().info('READY: use Nav2 Goal or navigate_to.py' if ready else 'NOT READY: commands stopped')
            self.last_status = ready
        output = Twist()
        if ready and now-self.last_command < 0.5:
            output.linear.x = max(-self.max_reverse_speed, min(self.max_speed, self.command.linear.x))
            limit = abs(output.linear.x) / self.radius
            output.angular.z = max(-limit, min(limit, self.command.angular.z))
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = NavigationGuard()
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
