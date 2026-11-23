#!/usr/bin/env python3
"""Wait for current camera-to-map TF before subscribing to RViz display data."""
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = Node('wait_rviz_tf', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer(node=node)
    listener = TransformListener(buffer, node)
    deadline = time.monotonic() + 90
    ready = False
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = node.get_clock().now()
            if now.nanoseconds > 0 and buffer.can_transform('map', 'camera_optical_frame', Time()):
                transform = buffer.lookup_transform('map', 'camera_optical_frame', Time())
                age = now.nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds
                if 0 <= age < 500_000_000:
                    ready = True
                    break
        if not ready:
            node.get_logger().warn('Camera TF startup wait expired; opening RViz for diagnosis')
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
