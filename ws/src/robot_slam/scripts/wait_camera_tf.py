#!/usr/bin/env python3
"""Wait for the real camera's optical frame before starting RGB-D mapping."""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('wait_camera_tf')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    base_frame = 'base_footprint'
    camera_frame = 'camera_color_optical_frame'
    node.get_logger().info(f'Waiting for camera TF: {base_frame} -> {camera_frame}')
    deadline = time.monotonic() + 30.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buffer.can_transform(base_frame, camera_frame, Time()):
                node.get_logger().info('Camera TF ready; starting RTAB-Map')
                return 0
        if rclpy.ok():
            node.get_logger().error(f'Timed out waiting for {base_frame} -> {camera_frame}')
        return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
