#!/usr/bin/env python3
"""Integration check. --drive runs a 32 m out-and-back route in the default garage.

Ground truth is read only for evaluation, never published to the SLAM graph.
Run on a freshly spawned default vehicle, with no other command publishers.
"""
import argparse
import json
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rtabmap_msgs.msg import Info, MapGraph, OdomInfo
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener


def timestamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pose_row(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return [timestamp(msg), p.x, p.y, p.z, q.x, q.y, q.z, q.w]


class MappingCheck(Node):
    def __init__(self):
        super().__init__('mapping_validation', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth, self.odometry, self.inliers = [], [], []
        self.lost = 0
        self.map = None
        self.cloud_points = 0
        self.nodes = 0
        self.loops, self.proximity = set(), set()
        self.subs = []
        for msg_type, topic, callback, qos in (
            (Odometry, '/sim/ground_truth', lambda m: self.truth.append(pose_row(m)), qos_profile_sensor_data),
            (Odometry, '/odom', lambda m: self.odometry.append(pose_row(m)), 10),
            (OdomInfo, '/rtabmap/odom_info', self.odom_info, 10),
            (MapGraph, '/rtabmap/mapGraph', self.graph, 10),
            (Info, '/rtabmap/info', self.info, 10),
            (OccupancyGrid, '/map', self.occupancy,
             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
            (PointCloud2, '/rtabmap/cloud_map', self.cloud, 1),
        ):
            self.subs.append(self.create_subscription(msg_type, topic, callback, qos))
        self.commands = self.create_publisher(Twist, '/cmd_vel', 10)
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)

    def odom_info(self, msg):
        self.lost += int(msg.lost)
        if not msg.lost:
            self.inliers.append(msg.inliers)

    def graph(self, msg):
        self.nodes = max(self.nodes, len(msg.poses_id))

    def info(self, msg):
        if msg.loop_closure_id:
            self.loops.add((msg.ref_id, msg.loop_closure_id))
        if msg.proximity_detection_id:
            self.proximity.add((msg.ref_id, msg.proximity_detection_id))

    def occupancy(self, msg):
        self.map = msg

    def cloud(self, msg):
        self.cloud_points = max(self.cloud_points, msg.width * msg.height)

    def wait_ready(self):
        deadline = time.monotonic() + 45
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.truth and len(self.odometry) >= 10 and self.map and self.cloud_points:
                return
        raise RuntimeError('Timed out waiting for truth, visual odometry, occupancy map and cloud')

    def segment(self, duration, linear=0.0, angular=0.0):
        start = self.get_clock().now().nanoseconds * 1e-9
        deadline = time.monotonic() + max(60, duration * 8)
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        print(f'Segment {duration:g} sim s: v={linear:g}, yaw_rate={angular:g}', flush=True)
        while self.get_clock().now().nanoseconds * 1e-9 - start < duration:
            if time.monotonic() > deadline:
                raise RuntimeError('Simulation stalled during drive')
            self.commands.publish(command)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.01)

    def report(self, drove):
        self.buffer.lookup_transform('map', 'camera_optical_frame', rclpy.time.Time())
        truth, odom = np.asarray(self.truth), np.asarray(self.odometry)
        odom = odom[(odom[:, 0] >= truth[0, 0]) & (odom[:, 0] <= truth[-1, 0])]
        if len(odom) < 10:
            raise RuntimeError('Too few overlapping odometry and truth samples')
        actual = np.column_stack([np.interp(odom[:, 0], truth[:, 0], truth[:, a]) for a in (1, 2, 3)])
        truth_q = np.array([np.interp(odom[0, 0], truth[:, 0], truth[:, a]) for a in (4, 5, 6, 7)])
        alignment = (Rotation.from_quat(odom[0, 4:8]).as_matrix()
                     @ Rotation.from_quat(truth_q).as_matrix().T)
        aligned = (actual - actual[0]) @ alignment.T + odom[0, 1:4]
        errors = np.linalg.norm(odom[:, 1:4] - aligned, axis=1)
        distance = float(np.linalg.norm(np.diff(truth[:, 1:4], axis=0), axis=1).sum())
        grid = np.asarray(self.map.data)
        result = {
            'status': 'PASS', 'drove': drove,
            'ground_truth_distance_m': distance,
            'visual_odometry_samples': len(odom), 'tracking_lost_messages': self.lost,
            'inliers_min_median_max': np.percentile(self.inliers, [0, 50, 100]).tolist(),
            'position_rmse_m_initial_pose_alignment_only': float(np.sqrt(np.mean(errors**2))),
            'position_max_error_m': float(errors.max()),
            'position_final_error_m': float(errors[-1]),
            'keyframes': self.nodes, 'global_loop_closures': len(self.loops),
            'proximity_closures': len(self.proximity), 'cloud_points': self.cloud_points,
            'occupancy_size': [self.map.info.width, self.map.info.height],
            'occupancy_resolution_m': self.map.info.resolution,
            'known_cells': int(np.count_nonzero(grid >= 0)),
            'occupied_cells': int(np.count_nonzero(grid > 50)),
            'tf_map_to_camera': True,
        }
        assert self.lost == 0, result
        assert self.nodes >= (10 if drove else 1), result
        assert result['known_cells'] > 100 and result['occupied_cells'] > 10, result
        if drove:
            assert distance > 25 and errors.max() < 0.5, result
        return result, odom, aligned


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('docs/validation/mapping'))
    args = parser.parse_args()
    rclpy.init()
    node = MappingCheck()
    try:
        node.wait_ready()
        if args.drive:
            p = node.truth[-1][1:4]
            if np.linalg.norm(np.array(p) - [-8, 0, 0]) > 0.15:
                raise RuntimeError(f'--drive requires fresh default spawn (-8,0,0), got {p}')
            node.segment(20, linear=0.6)
            node.segment(8, linear=0.5, angular=0.04)
            node.segment(2)
            node.segment(8, linear=-0.5, angular=-0.04)
            node.segment(20, linear=-0.6)
        node.segment(4)
        report, odom, truth = node.report(args.drive)
        args.output.mkdir(parents=True, exist_ok=True)
        (args.output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        np.savetxt(args.output / 'trajectory.csv', np.column_stack([odom[:, :4], truth]),
                   delimiter=',', header='sim_time,odom_x,odom_y,odom_z,truth_x,truth_y,truth_z')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        for _ in range(3):
            node.commands.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
