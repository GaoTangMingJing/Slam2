#!/usr/bin/env python3
"""Drive explicit Nav2 goals and record truth, localization and Ackermann limits.

Developer validation only: run with a dedicated simulation and no other controller.
Example: --goal 12 1 0 --goal 18 0 0
"""
import argparse
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rtabmap_msgs.msg import OdomInfo
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class NavigationCheck(Node):
    def __init__(self):
        super().__init__('navigation_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.ready = False
        self.truth, self.poses, self.commands, self.results = [], [], [], []
        self.plans = []
        self.lost = 0
        self.clouds = {'ground': 0, 'obstacles': 0}
        self.costmap = None
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.subs = [
            self.create_subscription(Bool, '/navigation/ready', self.state,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            self.create_subscription(Odometry, '/sim/ground_truth', self.ground_truth, qos_profile_sensor_data),
            self.create_subscription(OdomInfo, '/rtabmap/odom_info', self.odometry, 10),
            self.create_subscription(Twist, '/cmd_vel', self.command, 10),
            self.create_subscription(PointCloud2, '/camera/obstacles', self.obstacles, 1),
            self.create_subscription(PointCloud2, '/camera/ground', self.ground, 1),
            self.create_subscription(NavPath, '/plan', self.path, 1),
            self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.grid, 1),
        ]

    def state(self, msg):
        self.ready = msg.data

    def ground_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        angle = yaw(q)
        # The original map begins at base_footprint=(-8,0,0), yaw=0.
        self.truth.append([stamp(msg), p.x+8-0.8*math.cos(angle), p.y-0.8*math.sin(angle), angle])
        try:
            tf = self.buffer.lookup_transform('map', 'rear_axle_link', rclpy.time.Time())
            t, r = tf.transform.translation, tf.transform.rotation
            self.poses.append([stamp(tf), t.x, t.y, yaw(r)])
        except TransformException:
            pass

    def odometry(self, msg):
        self.lost += int(msg.lost)

    def command(self, msg):
        self.commands.append([self.get_clock().now().nanoseconds*1e-9, msg.linear.x, msg.angular.z])

    def obstacles(self, msg):
        self.clouds['obstacles'] = max(self.clouds['obstacles'], msg.width*msg.height)

    def ground(self, msg):
        self.clouds['ground'] = max(self.clouds['ground'], msg.width*msg.height)

    def path(self, msg):
        self.plans.append([[p.pose.position.x, p.pose.position.y] for p in msg.poses])

    def grid(self, msg):
        self.costmap = msg

    def wait(self, predicate, timeout):
        deadline = time.monotonic()+timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError('Navigation validation timed out')
            rclpy.spin_once(self, timeout_sec=0.1)

    def goal(self, x, y, heading, timeout):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(heading/2)
        goal.pose.pose.orientation.w = math.cos(heading/2)
        sent = self.client.send_goal_async(goal)
        self.wait(sent.done, 10)
        handle = sent.result()
        assert handle.accepted, 'Goal rejected'
        print(f'GOAL {x:g}, {y:g}, {heading:g}', flush=True)
        result = handle.get_result_async()
        try:
            self.wait(result.done, timeout)
        except BaseException:
            future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, future, timeout_sec=3)
            raise
        self.wait(lambda: bool(self.poses) and bool(self.truth), 5)
        final = self.poses[-1]
        error = math.hypot(final[1]-x, final[2]-y)
        item = {'goal': [x,y,heading], 'status': result.result().status,
                'localized_xy_error_m': error,
                'localized_yaw_error_rad': abs(math.atan2(math.sin(final[3]-heading), math.cos(final[3]-heading))),
                'truth_xy_error_m': math.hypot(self.truth[-1][1]-x,self.truth[-1][2]-y)}
        self.results.append(item)
        print(json.dumps(item), flush=True)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED, item
        assert error < 0.35, item

    def save(self, output):
        output.mkdir(parents=True, exist_ok=True)
        truth, poses, command = np.asarray(self.truth), np.asarray(self.poses), np.asarray(self.commands)
        valid = poses[(poses[:,0] >= truth[0,0]) & (poses[:,0] <= truth[-1,0])]
        actual = np.column_stack([np.interp(valid[:,0],truth[:,0],truth[:,a]) for a in (1,2)])
        error = np.linalg.norm(valid[:,1:3]-actual,axis=1)
        radius_violations = np.count_nonzero(np.abs(command[:,2]) > np.maximum(command[:,1],0)/4.3 + 1e-6)
        report = {'status': 'PASS', 'goals': self.results, 'tracking_lost_messages': self.lost,
                  'localization_xy_rmse_m_against_world_spawn': float(np.sqrt(np.mean(error**2))),
                  'localization_xy_max_error_m': float(error.max()),
                  'truth_distance_m': float(np.linalg.norm(np.diff(truth[:,1:3],axis=0),axis=1).sum()),
                  'maximum_speed_m_s': float(command[:,1].max()),
                  'turning_radius_limit_violations': int(radius_violations),
                  'reverse_command_count': int(np.count_nonzero(command[:,1] < -1e-6)),
                  'in_place_rotation_command_count': int(np.count_nonzero((command[:,1] < 1e-6) & (np.abs(command[:,2]) > 1e-6))),
                  'cloud_max_points': self.clouds, 'plans_received': len(self.plans)}
        assert radius_violations == 0 and report['reverse_command_count'] == 0, report
        assert report['in_place_rotation_command_count'] == 0 and self.lost == 0, report
        (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (output/'plans.json').write_text(json.dumps(self.plans)+'\n')
        np.savetxt(output/'trajectory.csv',np.column_stack([valid,actual]),delimiter=',',
                   header='sim_time,map_rear_x,map_rear_y,map_yaw,truth_rear_x,truth_rear_y')
        np.savetxt(output/'commands.csv',command,delimiter=',',header='sim_time,v,w')
        print(json.dumps(report,indent=2),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal',type=float,nargs=3,action='append',required=True,metavar=('X','Y','YAW'))
    parser.add_argument('--timeout',type=float,default=300)
    parser.add_argument('--output',type=Path,default=Path('docs/validation/navigation'))
    args=parser.parse_args()
    rclpy.init()
    node=NavigationCheck()
    try:
        node.wait(lambda: node.ready and node.client.server_is_ready() and bool(node.truth),90)
        for goal in args.goal:
            node.goal(*goal,timeout=args.timeout)
        # Include a settled stop after the final goal.
        end=time.monotonic()+2
        node.wait(lambda: time.monotonic() >= end,4)
        node.save(args.output)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
