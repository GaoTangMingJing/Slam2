"""Start RealSense and pure RGB-D mapping on the physical robot."""

from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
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
                'rviz': 'false',
                'database_path': LaunchConfiguration('database_path'),
                'camera_qos': '2',
                'wait_for_transform': '5.0',
            }.items(),
        )]

    return LaunchDescription([
        *extrinsics,
        DeclareLaunchArgument('database_path', default_value=str(database),
                              description='Path to a new RTAB-Map database.'),
        RegisterEventHandler(OnProcessExit(target_action=wait_camera_tf, on_exit=start_mapping)),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='camera_mount_tf', output='screen', arguments=transform_arguments),
        GroupAction(forwarding=False, actions=[
            SetRemap(src='/camera/camera/color/image_raw', dst='/camera/color/image_raw'),
            SetRemap(src='/camera/camera/color/camera_info', dst='/camera/color/camera_info'),
            SetRemap(src='/camera/camera/aligned_depth_to_color/image_raw',
                     dst='/camera/depth/image_raw'),
            SetRemap(src='/camera/camera/aligned_depth_to_color/camera_info',
                     dst='/camera/depth/camera_info'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
                launch_arguments={
                    'camera_namespace': 'camera',
                    'camera_name': 'camera',
                    'enable_sync': 'true',
                    'align_depth.enable': 'true',
                    'rgb_camera.color_profile': '640x480x30',
                    'depth_module.depth_profile': '640x480x30',
                }.items()),
        ]),
        wait_camera_tf,
    ])
