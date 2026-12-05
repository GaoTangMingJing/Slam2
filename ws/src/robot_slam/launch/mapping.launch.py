"""Start pure RGB-D mapping; every run creates a new database."""
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    share = Path(get_package_share_directory('robot_slam'))
    database = Path(LaunchConfiguration('database_path').perform(context)).expanduser().resolve()
    if database.exists():
        raise FileExistsError(f'Mapping needs a new database path; already exists: {database}')
    database.parent.mkdir(parents=True, exist_ok=True)
    config = str(share / 'config/mapping.yaml')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    transform_wait = ParameterValue(LaunchConfiguration('wait_for_transform'), value_type=float)
    # RTAB-Map also uses these reliability settings when publishing RGB-D and odometry.
    camera_qos = ParameterValue(LaunchConfiguration('camera_qos'), value_type=int)
    return [
        LogInfo(msg=f'RGB-D mapping database: {database} (saved on Ctrl+C)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_sim'), 'launch', 'sim.launch.py'])),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'publish_wheel_tf': 'false',
                'chassis_control': LaunchConfiguration('chassis_control'),
            }.items()),
        Node(package='rtabmap_sync', executable='rgbd_sync', name='rgbd_sync',
             namespace='rtabmap', output='screen',
             parameters=[config, clock, {
                 'approx_sync': ParameterValue(LaunchConfiguration('approx_sync'), value_type=bool),
                 'qos': camera_qos, 'qos_camera_info': camera_qos,
             }],
             arguments=['--ros-args', '--log-level', LaunchConfiguration('rtabmap_log_level')],
             remappings=[('rgb/image', LaunchConfiguration('rgb_topic')),
                         ('depth/image', LaunchConfiguration('depth_topic')),
                         ('rgb/camera_info', LaunchConfiguration('camera_info_topic'))]),
        Node(package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry',
             namespace='rtabmap', output='screen', parameters=[config, clock, {
                 'qos': camera_qos, 'wait_for_transform': transform_wait,
             }],
             arguments=['--ros-args', '--log-level', LaunchConfiguration('rtabmap_log_level')],
             remappings=[('odom', '/odom')]),
        Node(package='rtabmap_slam', executable='rtabmap', name='rtabmap',
             namespace='rtabmap', output='screen',
             arguments=[LaunchConfiguration('rtabmap_core_log_level'), '--ros-args',
                        '--log-level', LaunchConfiguration('rtabmap_log_level')],
             parameters=[config, clock, {
                 'database_path': str(database), 'qos_image': camera_qos, 'qos_odom': camera_qos,
                 'wait_for_transform': transform_wait,
             }],
             remappings=[('odom', '/odom'), ('map', '/map')],
             sigterm_timeout='30'),
        Node(package='rviz2', executable='rviz2', name='mapping_rviz',
             output='screen', parameters=[clock],
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    database = Path.cwd() / 'maps' / f'garage_{datetime.now():%Y%m%d_%H%M%S_%f}.db'
    return LaunchDescription([
        DeclareLaunchArgument('start_sim', default_value='true',
                              description='Start the existing robot_sim Fortress simulation.'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock; set false for a physical camera.'),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw',
                              description='Depth aligned to the RGB image.'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument('approx_sync', default_value='false',
                              description='Allow timestamp differences between camera inputs.'),
        DeclareLaunchArgument('camera_qos', default_value='1',
                              description='RGB-D input QoS reliability: 1 reliable, 2 best effort.'),
        DeclareLaunchArgument('wait_for_transform', default_value='0.2',
                              description='Maximum transform lookup wait in seconds.'),
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo GUI.'),
        DeclareLaunchArgument('chassis_control', default_value='independent',
                              description='independent wheel control or legacy Ackermann plugin'),
        DeclareLaunchArgument('rviz', default_value='true', description='Show the map in RViz2.'),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            FindPackageShare('robot_slam'), 'config', 'mapping.rviz']),
            description='RViz2 configuration file.'),
        DeclareLaunchArgument('rtabmap_log_level', default_value='error',
                              description='RTAB-Map/RGB-D log level; use info for per-frame diagnostics.'),
        DeclareLaunchArgument('rtabmap_core_log_level', default_value='--uerror',
                              description='RTAB-Map core logger level; use --uwarn for core warnings.'),
        DeclareLaunchArgument('database_path', default_value=str(database),
                              description='New .db file; existing files are never overwritten.'),
        OpaqueFunction(function=launch_setup),
    ])
