"""Load an RGB-D map snapshot and start Ackermann navigation."""
import copy
from datetime import datetime
from pathlib import Path
import sqlite3
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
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


def configure_normal_reverse(params, requested):
    value = requested.strip().lower()
    if value not in ('true', 'false'):
        raise ValueError('allow_reverse must be true or false')
    enabled = value == 'true'
    params['planner_server']['ros__parameters']['GridBased']['motion_model_for_search'] = (
        'REEDS_SHEPP' if enabled else 'DUBIN')
    return enabled


def configure_controller(params, requested, profile):
    mode = requested.strip().lower()
    if mode not in ('rpp', 'mppi'):
        raise ValueError('controller must be rpp or mppi')
    if mode == 'mppi':
        guard = params['navigation_guard']['ros__parameters']
        smoother = params['velocity_smoother']['ros__parameters']
        if profile['AckermannConstraints']['min_turning_r'] < guard['minimum_turning_radius']:
            raise ValueError('MPPI turning radius is below chassis limit')
        if profile['vx_max'] > min(guard['max_speed'], smoother['max_velocity'][0]) or abs(profile['vx_min']) > min(guard['max_speed'], abs(smoother['min_velocity'][0])):
            raise ValueError('MPPI speeds exceed downstream limits')
        if profile['prune_distance'] < profile['time_steps'] * profile['model_dt'] * max(profile['vx_max'], abs(profile['vx_min'])):
            raise ValueError('MPPI reference range is shorter than prediction travel')
        server = params['controller_server']['ros__parameters']
        server['controller_frequency'] = 1.0 / profile['model_dt']
        for name in ('FollowPath',):
            server[name] = copy.deepcopy(profile)
    return mode


def configure_displays(config, controller):
    for group in config['Visualization Manager']['Displays']:
        for display in group.get('Displays', []):
            name = display.get('Name', '')
            topic = display.get('Topic', {}).get('Value', '')
            if topic == '/received_global_plan':
                display['Name'] = 'MPPI Reference Path' if controller == 'mppi' else 'RPP Reference Path'
            if topic in ('/lookahead_collision_arc', '/lookahead_point'):
                display.update(Enabled=controller == 'rpp', Value=controller == 'rpp')
            if name == 'MPPI Optimized Trajectory':
                display.update(Enabled=controller == 'mppi', Value=controller == 'mppi')
    return config


def filter_rviz_displays(displays, *, show_camera, show_paths):
    result = []
    for display in displays:
        display_class = display.get('Class')
        topic = display.get('Topic', {}).get('Value')
        if not show_camera and display_class == 'rviz_default_plugins/Image':
            continue
        if not show_paths and (display_class == 'rviz_default_plugins/Path' or
                               topic in ('/trajectories', '/lookahead_point')):
            continue
        if 'Displays' in display:
            display = {**display, 'Displays': filter_rviz_displays(
                display['Displays'], show_camera=show_camera, show_paths=show_paths)}
        result.append(display)
    return result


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
    allow_reverse = configure_normal_reverse(
        params, LaunchConfiguration('allow_reverse').perform(context))
    controller = configure_controller(params, LaunchConfiguration('controller').perform(context),
        yaml.safe_load((share / 'config/mppi.yaml').read_text()))
    default_params = yaml.safe_load((bringup / 'params/nav2_params.yaml').read_text())
    # Use the BT libraries that ship with this installed Humble version.
    params['bt_navigator']['ros__parameters']['plugin_lib_names'] = (
        default_params['bt_navigator']['ros__parameters']['plugin_lib_names'])
    params['bt_navigator']['ros__parameters'].update({
        'default_nav_to_pose_bt_xml': str(share / 'config/navigate_to_pose.xml'),
        'default_nav_through_poses_bt_xml': str(share / 'config/navigate_through_poses.xml'),
    })
    rviz_path = Path(LaunchConfiguration('rviz_config').perform(context))
    default_rviz = rviz_path.resolve() == (share / 'config/navigation.rviz').resolve()
    show_camera = LaunchConfiguration('rviz_camera').perform(context).lower() == 'true'
    show_paths = LaunchConfiguration('rviz_paths').perform(context) == 'true'
    if default_rviz or not show_camera or not show_paths:
        display_config = yaml.safe_load(rviz_path.read_text())
        if default_rviz:
            configure_displays(display_config, controller)
        if not show_camera or not show_paths:
            manager = display_config['Visualization Manager']
            manager['Displays'] = filter_rviz_displays(
                manager['Displays'], show_camera=show_camera, show_paths=show_paths)
        rviz_path = session / 'navigation.rviz'
        rviz_path.write_text(yaml.safe_dump(display_config, sort_keys=False))
    runtime_params = session / 'nav2.yaml'
    debug_rviz = LaunchConfiguration('debug_rviz').perform(context).lower() == 'true'
    rviz_prefix = None
    if debug_rviz:
        import shutil
        if not shutil.which('gdb'):
            raise RuntimeError('debug_rviz requires gdb')
        rviz_prefix = ['gdb -q -batch -ex "set pagination off" '
                       '-ex "set debuginfod enabled off" '
                       '-ex "set logging file ' + str(session / 'rviz_backtrace.txt') + '" '
                       '-ex "set logging enabled on" -ex run '
                       '-ex "thread apply all bt 20" --args']
    runtime_params.write_text(yaml.safe_dump(params))
    mapping_config = str(slam / 'config/mapping.yaml')
    actions = [
        LogInfo(msg=f'Navigation controller: official {controller}'),
        LogInfo(msg=f'Navigation source map: {source}'),
        LogInfo(msg=f'Navigation session: {session}; original map is preserved'),
        LogInfo(msg=('Ordinary Nav2 goals: reverse enabled (Reeds-Shepp, max 1.5 m/s)' if
                     allow_reverse else 'Ordinary Nav2 goals: forward only (Dubins)')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory('robot_sim')) /
                                              'launch/sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_sim')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'publish_wheel_tf': 'false',
                              'chassis_control': LaunchConfiguration('chassis_control'),
                              'max_speed': str(params['navigation_guard']['ros__parameters']['max_speed']),
                              'minimum_turning_radius': str(params['navigation_guard']['ros__parameters']['minimum_turning_radius']),
                              'linear_acceleration': str(params['velocity_smoother']['ros__parameters']['max_accel'][0]),
                              'linear_deceleration': str(abs(params['velocity_smoother']['ros__parameters']['max_decel'][0])),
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
        if executable == 'controller_server' and controller == 'mppi':
            remappings.append(('transformed_global_plan', '/received_global_plan'))
        actions.append(Node(package=package, executable=executable, name=executable,
                            parameters=[str(runtime_params)], output='screen', remappings=remappings))
    rviz_wait = Node(package='robot_navigation', executable='wait_rviz_tf.py', output='screen',
                     condition=IfCondition(LaunchConfiguration('rviz')))
    actions.extend([
        LogInfo(msg=f'Navigation rosbag: {session / "rosbag"}',
                condition=IfCondition(LaunchConfiguration('record'))),
        # Optional, standard rosbag2 diagnostics. No camera images/depth are recorded.
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '--include-hidden-topics',
                 '-o', str(session / 'rosbag'),
                 '/clock', '/tf', '/tf_static', '/plan', '/received_global_plan',
                 '/lookahead_collision_arc', '/lookahead_point', '/trajectories', '/navigation/goal_footprint', '/odom', '/joint_states',
                 '/navigation/cmd_vel_raw', '/navigation/cmd_vel', '/navigation/cmd_vel_guarded',
                 '/cmd_vel', '/sim/cmd_vel',
                 '/sim/ground_truth', '/navigation/status', '/navigation/ready',
                 '/chassis/steering_target', '/chassis/status',
                 '/chassis/front_left_angle', '/chassis/front_right_angle',
                 '/chassis/rear_left_speed', '/chassis/rear_right_speed',
                 '/global_costmap/costmap', '/local_costmap/costmap',
                 '/local_costmap/published_footprint', '/camera/obstacles',
                 '/rtabmap/odom_info', '/rtabmap/localization_pose',
                 '/navigate_to_pose/_action/feedback', '/navigate_to_pose/_action/status',
                 '/follow_path/_action/feedback', '/follow_path/_action/status'],
            condition=IfCondition(LaunchConfiguration('record')), output='log',
            sigterm_timeout='30'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             # Servers may initialize before relocalization; the guard alone permits motion.
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': [name for _, name in servers]}]),
        Node(package='robot_navigation', executable='navigation_guard.py', name='navigation_guard',
             output='screen', parameters=[str(runtime_params)]),
        RegisterEventHandler(OnProcessExit(target_action=rviz_wait, on_exit=[
        Node(package='rviz2', executable='rviz2', name='navigation_rviz', output='screen',
             prefix=rviz_prefix,
             sigterm_timeout='10',
             parameters=[{'use_sim_time': True}],
             arguments=['-d', str(rviz_path)],
             condition=IfCondition(LaunchConfiguration('rviz')))])),
        rviz_wait,
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('database_path', default_value='',
                              description='Map .db; empty selects the latest map with >=2 keyframes in ./maps.'),
        DeclareLaunchArgument('start_sim', default_value='true'),
        DeclareLaunchArgument('chassis_control', default_value='independent',
                              description='independent (stop/align before reversing), or legacy; restart simulation to switch'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_camera', default_value='true', choices=['true', 'false'],
                              description='Load RViz Image displays. Disable to diagnose exit crashes.'),
        DeclareLaunchArgument('rviz_paths', default_value='true', choices=['true', 'false'],
                              description='Load RViz path, lookahead point and MPPI trajectory displays.'),
        DeclareLaunchArgument('debug_rviz', default_value='false',
                              description='Run RViz under gdb and save exit backtrace in the navigation session'),
        DeclareLaunchArgument('record', default_value='false',
                              description='Record paths, commands, steering and diagnostic poses with rosbag2.'),
        DeclareLaunchArgument('controller', default_value='rpp',
                              description='Official controller: rpp or mppi (Ackermann).'),
        DeclareLaunchArgument('allow_reverse', default_value='false',
                              description='Permit reverse segments in ordinary Nav2 Goal paths (true/false).'),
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
