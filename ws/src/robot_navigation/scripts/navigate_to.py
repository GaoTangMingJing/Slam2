#!/usr/bin/env python3
"""Send a map-frame goal to Nav2 and wait for the result (yaw is in radians)."""
import argparse
import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PolygonStamped, Point32
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from parking_geometry import (
    PARKING_POSITION_TOLERANCE, PARKING_YAW_TOLERANCE, correction_target, parking_error,
)


def wait(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError('Timed out waiting for navigation readiness or goal result')
        rclpy.spin_once(node, timeout_sec=0.1)


class ParkingMeasurement:
    def __init__(self, node):
        self.node = node
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        self.odometry = None
        self.subscription = node.create_subscription(
            Odometry, '/sim/ground_truth', self.receive_odometry, qos_profile_sensor_data)

    def receive_odometry(self, message):
        self.odometry = message

    def stopped_pose(self, timeout):
        earliest = self.node.get_clock().now().nanoseconds
        pose = None
        stopped_stamp = None

        def measure():
            nonlocal pose, stopped_stamp
            if self.odometry is None:
                return False
            stamp = Time.from_msg(self.odometry.header.stamp)
            twist = self.odometry.twist.twist
            if not (stamp.nanoseconds > earliest
                    and math.hypot(twist.linear.x, twist.linear.y) <= 0.03
                    and abs(twist.angular.z) <= 0.03):
                stopped_stamp = None
                return False
            # RGB-D transforms can lag behind faster Gazebo odometry. Keep the
            # first stopped sample so TF has time to cover that timestamp.
            if stopped_stamp is None:
                stopped_stamp = stamp
            try:
                transform = self.buffer.lookup_transform('map', 'rear_axle_link', stopped_stamp)
            except TransformException:
                return False
            t, q = transform.transform.translation, transform.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            if not all(math.isfinite(value) for value in (t.x, t.y, yaw)):
                return False
            pose = (t.x, t.y, yaw)
            return True

        try:
            wait(self.node, measure, min(timeout, 8.0))
        except TimeoutError as error:
            raise TimeoutError('Could not measure a fresh stopped rear-axle pose') from error
        if pose is None:
            raise RuntimeError('Parking measurement was interrupted')
        return pose


def main(argv=None, preview=False, verify_parking=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x', type=float, required=True)
    parser.add_argument('--y', type=float, required=True)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--timeout', type=float, default=300, help='Maximum wall seconds for navigation')
    args, ros_args = parser.parse_known_args(argv)
    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw, args.timeout)) or args.timeout <= 0:
        parser.error('Goal coordinates must be finite and timeout must be positive')
    rclpy.init(args=ros_args)
    node = Node('navigation_goal', parameter_overrides=[Parameter('use_sim_time', value=True)])
    ready = [False]
    sub = node.create_subscription(Bool, '/navigation/ready', lambda m: ready.__setitem__(0, m.data),
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    handle = None
    try:
        measurement = ParkingMeasurement(node) if verify_parking else None
        wait(node, lambda: ready[0] and client.server_is_ready(), 90)
        target = (args.x, args.y, args.yaw)
        if preview:
            from parking_geometry import footprint_corners
            publisher = node.create_publisher(PolygonStamped, '/navigation/goal_footprint',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            rectangle = PolygonStamped()
            rectangle.header.frame_id = 'map'
            rectangle.header.stamp = node.get_clock().now().to_msg()
            rectangle.polygon.points = [Point32(x=x, y=y, z=0.08)
                for x,y in footprint_corners(target)]
            publisher.publish(rectangle)
        deadline = time.monotonic() + args.timeout

        def run_goal(label, pose):
            nonlocal handle
            if time.monotonic() >= deadline:
                raise TimeoutError(f'{label}: navigation time budget exhausted')
            x, y, yaw = pose
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = node.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            sent = client.send_goal_async(goal)
            wait(node, sent.done, min(10.0, deadline - time.monotonic()))
            handle = sent.result()
            if not handle.accepted:
                raise RuntimeError(f'{label} rejected')
            print(f'{label} accepted: rear axle at map ({x:g}, {y:g}), yaw={yaw:g}', flush=True)
            result = handle.get_result_async()
            wait(node, result.done, deadline - time.monotonic())
            status = result.result().status
            handle = None
            return status

        def require_success(label, status):
            if status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'{label} failed: action status {status}')

        def measure_error(label):
            pose = measurement.stopped_pose(deadline - time.monotonic())
            distance, angle = parking_error(pose, target)
            print(f'{label} parking error: distance={distance:.3f} m, heading={math.degrees(angle):.2f}°',
                  flush=True)
            return pose, distance <= PARKING_POSITION_TOLERANCE and angle <= PARKING_YAW_TOLERANCE

        if measurement is None:
            require_success('Goal', run_goal('Goal', target))
        else:
            require_success('Parking goal', run_goal('Parking goal', target))
            stopped, within_tolerance = measure_error('Initial')
            if not within_tolerance:
                forward = correction_target(stopped, target)
                require_success('Pull-forward goal', run_goal('Pull-forward goal', forward))
                status = run_goal('Corrected parking goal', target)
                measure_error('Final')
                require_success('Corrected parking goal', status)
        print('SUCCEEDED: goal reached', flush=True)
    except (TimeoutError, RuntimeError, KeyboardInterrupt) as error:
        if handle is not None:
            cancelled = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancelled, timeout_sec=3)
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
