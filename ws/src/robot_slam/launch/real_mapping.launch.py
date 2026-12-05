"""Start RealSense and pure RGB-D mapping on the physical robot."""

from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    database = Path.cwd() / 'maps' / f'real_{datetime.now():%Y%m%d_%H%M%S_%f}.db'
    camera_pose = (
        ('x', '0.0'), ('y', '0.0'), ('z', '0.50'),
        ('roll', '0.0'), ('pitch', '0.0'), ('yaw', '0.0'),
    )
    extrinsics = [
        DeclareLaunchArgument(f'camera_{axis}', default_value=default,
                              description=f'Camera {axis} relative to base_footprint ({unit}).')
        for (axis, default), unit in zip(camera_pose, ('m', 'm', 'm', 'rad', 'rad', 'rad'))
    ]
    transform_arguments = ['--frame-id', 'base_footprint', '--child-frame-id', 'camera_link']
    for axis, _ in camera_pose:
        transform_arguments.extend([f'--{axis}', LaunchConfiguration(f'camera_{axis}')])

    wait_camera_tf = Node(package='robot_slam', executable='wait_camera_tf.py', output='screen')

    def start_mapping(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Camera TF was not ready'))]
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_slam'), 'launch', 'mapping.launch.py'])),
            launch_arguments={
                'start_sim': 'false',
                'use_sim_time': 'false',
                'rviz': LaunchConfiguration('rviz'),
                'rviz_config': PathJoinSubstitution([
                    FindPackageShare('robot_slam'), 'config', 'real_mapping.rviz']),
                'database_path': LaunchConfiguration('database_path'),
                'camera_qos': '2',
                'wait_for_transform': '5.0',
            }.items(),
        )]

    return LaunchDescription([
        *extrinsics,
        DeclareLaunchArgument('database_path', default_value=str(database),
                              description='Path to a new RTAB-Map database.'),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false'],
                              description='Show the real-camera map in RViz2.'),
        DeclareLaunchArgument('depth_spatial_filter', default_value='true',
                              choices=['true', 'false'],
                              description='Smooth depth within each frame while preserving edges.'),
        DeclareLaunchArgument('depth_temporal_filter', default_value='false',
                              choices=['true', 'false'],
                              description='Apply light temporal smoothing without filling invalid pixels.'),
        RegisterEventHandler(OnProcessExit(target_action=wait_camera_tf, on_exit=start_mapping)),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='camera_mount_tf', output='screen', arguments=transform_arguments),
        Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            namespace='camera', name='camera', output='screen', emulate_tty=True,
            parameters=[{
                'enable_color': True,
                'enable_depth': True,
                'enable_gyro': False,
                'enable_accel': False,
                'enable_motion': False,
                'publish_tf': True,
                'enable_sync': True,
                'align_depth.enable': True,
                'clip_distance': 3.0,
                'spatial_filter.enable': ParameterValue(
                    LaunchConfiguration('depth_spatial_filter'), value_type=bool),
                'spatial_filter.filter_smooth_alpha': 0.25,
                'spatial_filter.filter_magnitude': 2,
                'spatial_filter.filter_smooth_delta': 30,
                'spatial_filter.holes_fill': 0,
                'temporal_filter.enable': ParameterValue(
                    LaunchConfiguration('depth_temporal_filter'), value_type=bool),
                'temporal_filter.filter_smooth_alpha': 0.75,
                'temporal_filter.holes_fill': 0,
                'hole_filling_filter.enable': False,
                'rgb_camera.color_profile': '640x480x30',
                'depth_module.depth_profile': '848x480x30',
            }],
            remappings=[
                ('/camera/camera/color/image_raw', '/camera/color/image_raw'),
                ('/camera/camera/color/camera_info', '/camera/color/camera_info'),
                ('/camera/camera/aligned_depth_to_color/image_raw', '/camera/depth/image_raw'),
                ('/camera/camera/aligned_depth_to_color/camera_info', '/camera/depth/camera_info'),
            ],
        ),
        wait_camera_tf,
    ])
