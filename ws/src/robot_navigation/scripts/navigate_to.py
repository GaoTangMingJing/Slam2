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
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PolygonStamped, Point32
from std_msgs.msg import Bool


def wait(node, predicate, timeout):
    deadline = time.monotonic() + timeout
    while rclpy.ok() and not predicate():
        if time.monotonic() >= deadline:
            raise TimeoutError('Timed out waiting for navigation readiness or goal result')
        rclpy.spin_once(node, timeout_sec=0.1)


def main(argv=None, preview=False):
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
        wait(node, lambda: ready[0] and client.server_is_ready(), 90)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = args.x, args.y
        goal.pose.pose.orientation.z = math.sin(args.yaw/2)
        goal.pose.pose.orientation.w = math.cos(args.yaw/2)
        if preview:
            from parking_geometry import footprint_corners
            publisher = node.create_publisher(PolygonStamped, '/navigation/goal_footprint',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            rectangle = PolygonStamped()
            rectangle.header = goal.pose.header
            rectangle.polygon.points = [Point32(x=x, y=y, z=0.08)
                for x,y in footprint_corners((args.x,args.y,args.yaw))]
            publisher.publish(rectangle)
        sent = client.send_goal_async(goal)
        wait(node, sent.done, 10)
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError('Navigation goal rejected')
        print(f'Goal accepted: rear axle at map ({args.x:g}, {args.y:g}), yaw={args.yaw:g}', flush=True)
        result = handle.get_result_async()
        wait(node, result.done, args.timeout)
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Navigation failed: action status {status}')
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
