#!/usr/bin/env python3
"""Measure the original RGB-D input without moving the robot or changing the camera."""
import argparse
from collections import OrderedDict
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener


def stamp(message):
    return message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec


def image_array(message):
    if message.encoding == 'rgb8':
        return np.ndarray((message.height, message.width, 3), dtype=np.uint8,
                          buffer=message.data, strides=(message.step, 3, 1))
    dtype = np.dtype('>f4' if message.is_bigendian else '<f4')
    return np.ndarray((message.height, message.width), dtype=dtype,
                      buffer=message.data, strides=(message.step, 4))


class InputCheck(Node):
    def __init__(self):
        super().__init__('rgbd_input_check', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.pending = OrderedDict()
        self.times = {key: [] for key in ('rgb', 'depth', 'info')}
        self.errors = []
        self.matched = []
        self.latest = None
        self.subs = []
        # Match the existing ros_gz_bridge RELIABLE publishers for these large images.
        image_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        for key, topic, msg_type in (
            ('rgb', '/camera/color/image_raw', Image),
            ('depth', '/camera/depth/image_raw', Image),
            ('info', '/camera/color/camera_info', CameraInfo),
        ):
            self.subs.append(self.create_subscription(
                msg_type, topic, lambda msg, key=key: self.receive(key, msg), image_qos))
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)

    def receive(self, key, message):
        timestamp = stamp(message)
        previous = self.times[key]
        if previous and timestamp <= previous[-1]:
            self.errors.append(f'{key}: non-increasing timestamp')
        previous.append(timestamp)
        self.pending.setdefault(timestamp, {})[key] = message
        messages = self.pending[timestamp]
        if len(messages) == 3:
            self.latest = messages
            self.matched.append(timestamp)
            del self.pending[timestamp]
        while len(self.pending) > 10:
            self.pending.popitem(last=False)

    def report(self, elapsed):
        if self.latest is None or len(self.matched) < 10:
            raise RuntimeError(f'Need >=10 exact RGB/depth/CameraInfo triples; got {len(self.matched)}. '
                               f'Received: { {k: len(v) for k, v in self.times.items()} }')
        rgb, depth, info = (self.latest[key] for key in ('rgb', 'depth', 'info'))
        if rgb.encoding != 'rgb8' or depth.encoding != '32FC1':
            raise RuntimeError(f'Unexpected encodings: {rgb.encoding}, {depth.encoding}')
        if len({(msg.width, msg.height) for msg in (rgb, depth, info)}) != 1:
            raise RuntimeError('RGB/depth/CameraInfo dimensions differ')
        if any(msg.header.frame_id != 'camera_optical_frame' for msg in (rgb, depth, info)):
            raise RuntimeError('Expected camera_optical_frame on all three inputs')
        if not all(len(msg.data) == msg.step * msg.height for msg in (rgb, depth)):
            raise RuntimeError('Image buffer size does not match row stride')
        k = np.asarray(info.k).reshape(3, 3)
        if not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0:
            raise RuntimeError('Invalid camera intrinsics')
        if not (0 <= k[0, 2] < rgb.width and 0 <= k[1, 2] < rgb.height):
            raise RuntimeError('Principal point is outside the image')
        if any(abs(v) > 1e-9 for v in info.d):
            raise RuntimeError('Images have distortion; rectify before mapping')
        transform = self.buffer.lookup_transform(
            'base_footprint', 'camera_optical_frame', rclpy.time.Time())
        image, depths = image_array(rgb), image_array(depth)
        valid = np.isfinite(depths) & (depths > 0)
        if np.count_nonzero(valid) < 100:
            raise RuntimeError('Too few finite positive depth pixels')
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        keypoints = cv2.ORB_create(nfeatures=1500).detect(gray, None)
        positive = depths[valid]
        rates = {}
        for key, times in self.times.items():
            intervals = np.diff(times) * 1e-9
            rates[key] = {
                'received': len(times),
                'sim_hz': float((len(times)-1) / ((times[-1]-times[0])*1e-9)) if len(times) > 1 else 0,
                'wall_hz': len(times) / elapsed,
                'max_interval_sim_ms': float(intervals.max()*1000) if len(intervals) else 0,
            }
        warnings = []
        if len(keypoints) < 100:
            warnings.append('Few ORB keypoints: tracking may fail on this view.')
        if float(valid.mean()) < 0.2:
            warnings.append('Less than 20% valid depth; check view or sensor.')
        match_ratio = len(self.matched) / min(len(t) for t in self.times.values())
        if match_ratio < 0.9:
            warnings.append('Less than 90% of received frames form exact triples; inspect transport/load.')
        if self.errors:
            raise RuntimeError('; '.join(sorted(set(self.errors))))
        if self.get_clock().now().nanoseconds <= 0:
            raise RuntimeError('Simulation clock is not advancing')
        return {
            'status': 'PASS',
            'resolution': [rgb.width, rgb.height],
            'rgb_encoding': rgb.encoding,
            'depth_encoding': depth.encoding,
            'depth_unit': 'metres (Gazebo 32FC1, depth_scale=1)',
            'frame_id': rgb.header.frame_id,
            'intrinsics': k.tolist(),
            'distortion': list(info.d),
            'exact_triples': len(self.matched),
            'exact_match_ratio': match_ratio,
            'rates': rates,
            'valid_depth_fraction': float(valid.mean()),
            'depth_percentiles_m_p1_p50_p99': np.percentile(positive, [1, 50, 99]).tolist(),
            'center_depth_m': float(depths[depth.height//2, depth.width//2])
            if valid[depth.height//2, depth.width//2] else None,
            'grayscale_std': float(gray.std()),
            'laplacian_variance': float(cv2.Laplacian(gray, cv2.CV_64F).var()),
            'orb_keypoints': len(keypoints),
            'camera_origin_in_base_footprint_m': [getattr(transform.transform.translation, a) for a in 'xyz'],
            'warnings': warnings,
        }, image, depths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=8, help='Wall seconds of input to measure')
    parser.add_argument('--timeout', type=float, default=45, help='Maximum wall seconds including startup')
    parser.add_argument('--output', type=Path, help='Write report.json, rgb.png and depth.png here')
    args, ros_args = parser.parse_known_args()
    if not (0 < args.duration <= args.timeout):
        parser.error('Require 0 < duration <= timeout')
    rclpy.init(args=ros_args)
    node = InputCheck()
    started = time.monotonic()
    first_frame = None
    try:
        while time.monotonic() - started < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.latest and first_frame is None:
                first_frame = time.monotonic()
            if first_frame is not None and time.monotonic() - first_frame >= args.duration:
                break
        elapsed = time.monotonic() - first_frame if first_frame is not None else time.monotonic() - started
        report, rgb, depths = node.report(elapsed)
        print(json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False))
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            (args.output / 'report.json').write_text(
                json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
            cv2.imwrite(str(args.output / 'rgb.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            valid = np.isfinite(depths) & (depths > 0)
            scaled = np.zeros(depths.shape, dtype=np.uint8)
            scaled[valid] = (np.clip(depths[valid], 0, 30) / 30 * 255).astype(np.uint8)
            preview = cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO)
            preview[~valid] = 0
            cv2.imwrite(str(args.output / 'depth.png'), preview)
    except (RuntimeError, LookupError, TransformException) as error:
        parser.exit(1, f'FAIL: {error}\n')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
