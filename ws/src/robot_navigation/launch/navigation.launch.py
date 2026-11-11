"""Load an RGB-D map snapshot and start forward Ackermann navigation."""
from datetime import datetime
from pathlib import Path
import sqlite3
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def choose_database(requested):
    if requested:
        candidates = [Path(requested).expanduser().resolve()]
    else:
        candidates = sorted((Path.cwd() / 'maps').glob('garage_*.db'),
                            key=lambda p: p.stat().st_mtime, reverse=True)
    for path in candidates:
        if not path.is_file():
            raise FileNotFoundError(path)
        with sqlite3.connect(path.as_uri() + '?mode=ro', uri=True) as database:
            count = database.execute('SELECT count(*) FROM Node WHERE weight>=0').fetchone()[0]
        if count >= 2:
            return path
        if requested:
            raise ValueError(f'Map needs at least two keyframes: {path}')
    raise FileNotFoundError('No mapped database found in ./maps; provide database_path:=/path/map.db')


def launch_setup(context):
    share = Path(get_package_share_directory('robot_navigation'))
    slam = Path(get_package_share_directory('robot_slam'))
    bringup = Path(get_package_share_directory('nav2_bringup'))
    source = choose_database(LaunchConfiguration('database_path').perform(context))
    session = Path.cwd() / 'navigation_runs' / f'nav_{datetime.now():%Y%m%d_%H%M%S_%f}'
    session.mkdir(parents=True)
    snapshot = session / 'localization.db'
    # SQLite backup also produces a consistent snapshot if the source has a journal.
    with sqlite3.connect(source.as_uri() + '?mode=ro', uri=True) as original:
        with sqlite3.connect(snapshot) as destination:
            original.backup(destination)
    exporter = Path(get_package_prefix('robot_navigation')) / 'lib/robot_navigation/prepare_navigation_map'
    with (session / 'export.log').open('w') as log:
        subprocess.run([str(exporter), str(snapshot), str(session / 'map'), '2.4'],
                       stdout=log, stderr=subprocess.STDOUT, check=True, timeout=120)
    map_yaml = session / 'map.yaml'
    if not map_yaml.is_file():
        raise RuntimeError(f'No occupancy map exported; inspect {session / "export.log"}')
    params = yaml.safe_load((share / 'config/nav2.yaml').read_text())
    default_params = yaml.safe_load((bringup / 'params/nav2_params.yaml').read_text())
    # Use the BT libraries that ship with this installed Humble version.
    params['bt_navigator']['ros__parameters']['plugin_lib_names'] = (
        default_params['bt_navigator']['ros__parameters']['plugin_lib_names'])
    params['bt_navigator']['ros__parameters'].update({
        'default_nav_to_pose_bt_xml': str(share / 'config/navigate_to_pose.xml'),
        'default_nav_through_poses_bt_xml': str(share / 'config/navigate_through_poses.xml'),
    })
    runtime_params = session / 'nav2.yaml'
    runtime_params.write_text(yaml.safe_dump(params))
    mapping_config = str(slam / 'config/mapping.yaml')
    actions = [
        LogInfo(msg=f'Navigation source map: {source}'),
        LogInfo(msg=f'Navigation session: {session}; original map is preserved'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory('robot_sim')) /
                                              'launch/sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'publish_wheel_tf': 'false',
                              'x': LaunchConfiguration('x'), 'y': LaunchConfiguration('y'),
                              'yaw': LaunchConfiguration('yaw')}.items()),
        Node(package='tf2_ros', executable='static_transform_publisher', name='rear_axle_tf',
             arguments=['--x', '-0.8', '--y', '0', '--z', '0',
                        '--frame-id', 'base_footprint', '--child-frame-id', 'rear_axle_link'],
             parameters=[{'use_sim_time': True}]),
        Node(package='rtabmap_sync', executable='rgbd_sync', namespace='rtabmap', name='rgbd_sync',
             parameters=[mapping_config], output='screen',
             arguments=['--ros-args', '--log-level', LaunchConfiguration('rtabmap_log_level')],
             remappings=[('rgb/image', '/camera/color/image_raw'),
                         ('depth/image', '/camera/depth/image_raw'),
                         ('rgb/camera_info', '/camera/color/camera_info')]),
        Node(package='rtabmap_odom', executable='rgbd_odometry', namespace='rtabmap',
             name='rgbd_odometry', parameters=[mapping_config], output='screen',
             arguments=['--ros-args', '--log-level', LaunchConfiguration('rtabmap_log_level')],
             remappings=[('odom', '/odom')]),
        Node(package='rtabmap_slam', executable='rtabmap', namespace='rtabmap', name='rtabmap',
             arguments=[LaunchConfiguration('rtabmap_core_log_level'), '--ros-args',
                        '--log-level', LaunchConfiguration('rtabmap_log_level')],
             parameters=[mapping_config, str(share / 'config/localization.yaml'),
                         {'database_path': str(snapshot),
                          'initial_pose': LaunchConfiguration('initial_pose').perform(context)}],
             output='screen', sigterm_timeout='30',
             remappings=[('odom', '/odom'), ('map', '/rtabmap/localization_map'),
                         ('initialpose', '/initialpose')]),
        Node(package='rtabmap_util', executable='point_cloud_xyz', name='depth_cloud',
             output='screen',
             parameters=[{'use_sim_time': True, 'approx_sync': False, 'qos': 1,
                          'qos_camera_info': 1, 'decimation': 8, 'voxel_size': 0.10,
                          'min_depth': 0.1, 'max_depth': 10.0}],
             remappings=[('depth/image', '/camera/depth/image_raw'),
                         ('depth/camera_info', '/camera/depth/camera_info'),
                         ('cloud', '/camera/cloud')]),
        Node(package='rtabmap_util', executable='obstacles_detection', name='depth_obstacles',
             output='screen',
             parameters=[{'use_sim_time': True, 'frame_id': 'base_footprint', 'qos': 1,
                          'Grid/NormalsSegmentation': 'false', 'Grid/MaxGroundHeight': '0.15',
                          'Grid/MaxObstacleHeight': '2.4', 'Grid/CellSize': '0.10',
                          'Grid/RangeMax': '10.0', 'Grid/MinClusterSize': '3'}],
             remappings=[('cloud', '/camera/cloud'), ('ground', '/camera/ground'),
                         ('obstacles', '/camera/obstacles')]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'use_sim_time': True, 'yaml_filename': str(map_yaml)}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}]),
    ]
    servers = [('nav2_planner', 'planner_server'), ('nav2_controller', 'controller_server'),
               ('nav2_behaviors', 'behavior_server'),
               ('nav2_bt_navigator', 'bt_navigator'), ('nav2_waypoint_follower', 'waypoint_follower'),
               ('nav2_velocity_smoother', 'velocity_smoother')]
    for package, executable in servers:
        remappings = []
        if executable in ('controller_server', 'behavior_server'):
            remappings = [('cmd_vel', '/navigation/cmd_vel_raw')]
        elif executable == 'velocity_smoother':
            remappings = [('cmd_vel', '/navigation/cmd_vel_raw'),
                          ('cmd_vel_smoothed', '/navigation/cmd_vel')]
        actions.append(Node(package=package, executable=executable, name=executable,
                            parameters=[str(runtime_params)], output='screen', remappings=remappings))
    actions.extend([
        LogInfo(msg=f'Navigation rosbag: {session / "rosbag"}',
                condition=IfCondition(LaunchConfiguration('record'))),
        # Optional, standard rosbag2 diagnostics. No camera images/depth are recorded.
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '--include-hidden-topics',
                 '-o', str(session / 'rosbag'),
                 '/clock', '/tf', '/tf_static', '/plan', '/received_global_plan',
                 '/lookahead_collision_arc', '/lookahead_point', '/odom', '/joint_states',
                 '/navigation/cmd_vel_raw', '/navigation/cmd_vel', '/cmd_vel', '/sim/cmd_vel',
                 '/sim/ground_truth', '/navigation/status', '/navigation/ready',
                 '/global_costmap/costmap', '/local_costmap/costmap',
                 '/local_costmap/published_footprint', '/camera/obstacles',
                 '/rtabmap/odom_info', '/rtabmap/localization_pose',
                 '/navigate_to_pose/_action/feedback', '/navigate_to_pose/_action/status'],
            condition=IfCondition(LaunchConfiguration('record')), output='log',
            sigterm_timeout='30'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             # Servers may initialize before relocalization; the guard alone permits motion.
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': [name for _, name in servers]}]),
        Node(package='robot_navigation', executable='navigation_guard.py', name='navigation_guard',
             output='screen', parameters=[str(runtime_params)]),
        Node(package='rviz2', executable='rviz2', name='navigation_rviz', output='screen',
             parameters=[{'use_sim_time': True}],
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('database_path', default_value='',
                              description='Map .db; empty selects the latest map with >=2 keyframes in ./maps.'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record paths, commands, steering and diagnostic poses with rosbag2.'),
        DeclareLaunchArgument('rtabmap_log_level', default_value='error',
                              description='RTAB-Map/RGB-D log level; use info for per-frame diagnostics.'),
        DeclareLaunchArgument('rtabmap_core_log_level', default_value='--uerror',
                              description='RTAB-Map core logger level; use --uwarn for core warnings.'),
        DeclareLaunchArgument('rviz_config', default_value=str(
            Path(get_package_share_directory('robot_navigation')) / 'config/navigation.rviz')),
        DeclareLaunchArgument('x', default_value='-8.0', description='Gazebo spawn x in world coordinates.'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('initial_pose', default_value='0 0 0 0 0 0',
                              description='Initial base_footprint pose in map: x y z roll pitch yaw.'),
        OpaqueFunction(function=launch_setup),
    ])
