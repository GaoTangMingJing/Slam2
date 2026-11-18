#!/usr/bin/env python3
"""Park rear-first in numbered garage bays using official Nav2 actions."""
import argparse
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PolygonStamped, Point32
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from nav2_msgs.action import FollowPath, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
import yaml

from parking_geometry import bay_poses, reverse_line, transform_pose, footprint_blocked, footprint_corners


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def pose_message(values, stamp):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.header.stamp = stamp
    message.pose.position.x, message.pose.position.y = values[:2]
    message.pose.orientation.z = math.sin(values[2]/2)
    message.pose.orientation.w = math.cos(values[2]/2)
    return message


class Parking(Node):
    def __init__(self):
        super().__init__('garage_parking', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.ready = False
        self.maps = {}
        self.reverse_seen = False
        self.stationary_since = None
        self.active_handle = None
        self.pending_goal = None
        self.result_future = None
        self.goal_status = {}
        self.docking_path = None
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/navigation/ready', self.readiness, qos)
        for topic in ('/global_costmap/costmap', '/local_costmap/costmap'):
            self.create_subscription(OccupancyGrid, topic,
                lambda msg, name=topic: self.maps.__setitem__(name, (time.monotonic(), msg)), qos)
        self.create_subscription(Odometry, '/odom', self.odometry, 10)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.follower = ActionClient(self, FollowPath, '/follow_path')
        self.parking_state = self.create_client(Trigger, '/parking/lifecycle_manager_parking/is_active')
        self.cancel_clients = {
            name: self.create_client(CancelGoal, f'/{name}/_action/cancel_goal')
            for name in ('navigate_to_pose', 'follow_path')
        }
        for name in self.cancel_clients:
            self.create_subscription(GoalStatusArray, f'/{name}/_action/status',
                lambda msg, action=name: self.goal_status.__setitem__(action, msg.status_list), qos)
        self.path_pub = self.create_publisher(NavPath, '/parking/reverse_path', qos)
        self.target_pub = self.create_publisher(PolygonStamped, '/parking/target_footprint', qos)
        self.target_pose_pub = self.create_publisher(PoseStamped, '/parking/target_pose', qos)

    def readiness(self, message):
        self.ready = message.data

    def odometry(self, message):
        stopped = abs(message.twist.twist.linear.x) < 0.03 and abs(message.twist.twist.angular.z) < 0.03
        self.stationary_since = (self.stationary_since or time.monotonic()) if stopped else None
        if self.docking_path is not None and message.twist.twist.linear.x < -0.02:
            self.reverse_seen = True

    def wait(self, predicate, timeout, moving=False):
        deadline = time.monotonic()+timeout
        checked = 0.0
        while rclpy.ok() and not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError('Parking timed out')
            rclpy.spin_once(self, timeout_sec=0.1)
            if moving and not self.ready:
                raise RuntimeError('Visual localization or input became unavailable; parking cancelled')
            if moving and self.docking_path is not None and time.monotonic()-checked > 0.5:
                self.check_path(self.docking_path)
                checked = time.monotonic()
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during parking')

    def check_path(self, points, topics=('/global_costmap/costmap', '/local_costmap/costmap')):
        for topic in topics:
            received, grid = self.maps[topic]
            if time.monotonic()-received > 5:
                raise RuntimeError(f'Stale costmap: {topic}')
            transform = self.tf.lookup_transform(grid.header.frame_id, 'map', rclpy.time.Time())
            offset = (transform.transform.translation.x, transform.transform.translation.y,
                      yaw(transform.transform.rotation))
            origin = (grid.info.origin.position.x, grid.info.origin.position.y,
                      yaw(grid.info.origin.orientation))
            for point in points:
                error = footprint_blocked(grid.data, grid.info.width, grid.info.height,
                    grid.info.resolution, origin, transform_pose(point, offset))
                if error:
                    raise RuntimeError(f'Parking path blocked on {topic}: {error}')

    def execute(self, client, goal, timeout):
        if not self.ready:
            raise RuntimeError('Navigation is not ready')
        pending = client.send_goal_async(goal)
        self.pending_goal = pending
        # Obtain the handle even if readiness changes, so it can be cancelled.
        self.wait(pending.done, 10)
        self.active_handle = pending.result()
        self.pending_goal = None
        if not self.active_handle.accepted:
            self.active_handle = None
            raise RuntimeError('Nav2 rejected the parking goal')
        self.result_future = self.active_handle.get_result_async()
        self.wait(self.result_future.done, timeout, moving=True)
        status = self.result_future.result().status
        self.result_future = None
        self.active_handle = None
        if status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Nav2 parking phase failed: status={status}')

    def parking_planner_ready(self):
        if not self.parking_state.wait_for_service(timeout_sec=30):
            raise RuntimeError('Parking planner lifecycle manager is unavailable')
        deadline = time.monotonic()+30
        while time.monotonic() < deadline:
            request = self.parking_state.call_async(Trigger.Request())
            self.wait(request.done, 5)
            if request.result().success:
                return
            rclpy.spin_once(self, timeout_sec=0.25)
        raise RuntimeError('Parking planner did not become active')

    def clear_previous_goals(self):
        # A custom parking BT cannot preempt an active goal using the normal BT.
        # Cancel both action types, then wait until Nav2 has finished stopping.
        terminal = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                    GoalStatus.STATUS_ABORTED)
        cancelled = {}
        for name, client in self.cancel_clients.items():
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError(f'Nav2 cancellation service unavailable: {name}')
            future = client.call_async(CancelGoal.Request())  # Zero ID/stamp means all goals.
            self.wait(future.done, 5)
            response = future.result()
            if response.return_code not in (CancelGoal.Response.ERROR_NONE,
                                            CancelGoal.Response.ERROR_GOAL_TERMINATED):
                raise RuntimeError(f'Could not cancel previous {name} goal: {response.return_code}')
            cancelled[name] = {bytes(item.goal_id.uuid) for item in response.goals_canceling}
        if any(cancelled.values()):
            self.wait(lambda: all(
                all(any(bytes(item.goal_info.goal_id.uuid) == goal_id and
                        item.status in terminal for item in self.goal_status.get(name, []))
                    for goal_id in ids)
                for name, ids in cancelled.items()), 10)
            self.wait(lambda: self.stationary_since is not None and
                      time.monotonic()-self.stationary_since >= 0.5, 5)

    def cancel(self):
        if self.pending_goal is not None and not self.pending_goal.done() and rclpy.ok():
            rclpy.spin_until_future_complete(self, self.pending_goal, timeout_sec=3)
        if self.pending_goal is not None and self.pending_goal.done():
            self.active_handle = self.pending_goal.result()
        self.pending_goal = None
        if self.active_handle is not None and self.active_handle.accepted and rclpy.ok():
            future = self.active_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=3)
            if self.result_future is None:
                self.result_future = self.active_handle.get_result_async()
            if not self.result_future.done():
                rclpy.spin_until_future_complete(self, self.result_future, timeout_sec=8)
            self.active_handle = None
            self.result_future = None


def main():
    share = Path(get_package_share_directory('robot_navigation'))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bay', type=int, choices=range(1,9))
    parser.add_argument('--list', action='store_true', help='Print all bay poses without moving')
    parser.add_argument('--dry-run', action='store_true', help='Print selected bay poses without moving')
    parser.add_argument('--config', type=Path, default=share/'config/parking_bays.yaml')
    parser.add_argument('--world-in-map', type=float, nargs=3, metavar=('X','Y','YAW'))
    parser.add_argument('--timeout', type=float, default=300)
    args, ros_args = parser.parse_known_args()
    config = yaml.safe_load(args.config.read_text())
    if args.world_in_map is not None:
        config['world_in_map'] = args.world_in_map
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('Timeout must be positive')
    if not args.list and args.bay is None:
        parser.error('Select --bay 1..8, or --list')
    numbers = range(1,9) if args.list else [args.bay]
    for number in numbers:
        stage, parked = bay_poses(config, number)
        print(f'Bay {number}: staging rear axle {stage}; parked rear axle {parked}', flush=True)
    if args.list or args.dry_run:
        return
    points = reverse_line(stage, parked, config['path_step'])
    rclpy.init(args=ros_args)
    node = Parking()
    try:
        target = pose_message(parked, node.get_clock().now().to_msg())
        rectangle = PolygonStamped()
        rectangle.header = target.header
        rectangle.polygon.points = [Point32(x=x, y=y, z=0.08)
                                    for x,y in footprint_corners(parked)]
        node.target_pub.publish(rectangle)
        node.target_pose_pub.publish(target)
        # Preview the complete reverse segment before approaching the bay.
        preview = NavPath()
        preview.header = target.header
        preview.poses = [pose_message(p, target.header.stamp) for p in points]
        node.path_pub.publish(preview)
        node.wait(lambda: node.ready and len(node.maps)==2 and
                  node.navigator.server_is_ready() and node.follower.server_is_ready(), 90)
        node.parking_planner_ready()
        node.clear_previous_goals()
        node.check_path(points, topics=('/global_costmap/costmap',))
        approach = NavigateToPose.Goal()
        approach.pose = pose_message(stage, node.get_clock().now().to_msg())
        approach.behavior_tree = str(share/'config/parking_approach.xml')
        print('APPROACH: normal navigation speed and controller to the bay entrance', flush=True)
        node.execute(node.navigator, approach, args.timeout)
        node.wait(lambda: node.stationary_since is not None and
                  time.monotonic()-node.stationary_since >= 0.5, 8, moving=True)
        # Check actual staged rear-axle alignment before committing to reverse.
        tr = node.tf.lookup_transform('map', 'rear_axle_link', rclpy.time.Time())
        heading_error = math.atan2(math.sin(yaw(tr.transform.rotation)-stage[2]),
                                  math.cos(yaw(tr.transform.rotation)-stage[2]))
        if math.hypot(tr.transform.translation.x-stage[0], tr.transform.translation.y-stage[1]) > 0.22 or abs(heading_error) > 0.17:
            raise RuntimeError('Staging alignment exceeds normal navigation tolerance; reverse parking not started')
        node.check_path(points)
        node.docking_path = points
        path = NavPath()
        path.header.frame_id = 'map'
        path.header.stamp = node.get_clock().now().to_msg()
        path.poses = [pose_message(p, path.header.stamp) for p in points]
        node.path_pub.publish(path)
        docking = FollowPath.Goal(path=path, controller_id='ParkingPath',
                                  goal_checker_id='parking_goal_checker')
        print('REVERSE: RPP tracks the bay centerline, maximum 1.5 m/s', flush=True)
        node.execute(node.follower, docking, args.timeout)
        node.wait(lambda: node.stationary_since is not None and
                  time.monotonic()-node.stationary_since >= 0.5, 8, moving=True)
        if not node.reverse_seen:
            raise RuntimeError('Nav2 reported completion without confirmed reverse odometry')
        tr = node.tf.lookup_transform('map', 'rear_axle_link', rclpy.time.Time())
        heading_error = math.atan2(math.sin(yaw(tr.transform.rotation)-parked[2]),
                                  math.cos(yaw(tr.transform.rotation)-parked[2]))
        if math.hypot(tr.transform.translation.x-parked[0], tr.transform.translation.y-parked[1]) > 0.18 or abs(heading_error) > 0.08:
            raise RuntimeError('Final parking pose failed verification')
        print(f'SUCCEEDED: parked rear-first in bay {args.bay}', flush=True)
    except (Exception, KeyboardInterrupt) as error:
        node.cancel()
        parser.exit(1, f'Parking stopped: {error}\n')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
