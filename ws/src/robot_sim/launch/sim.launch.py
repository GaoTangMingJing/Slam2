"""Launch the Fortress robot, RGB-D bridge and command watchdog."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def launch_setup(context):
    share = get_package_share_directory('robot_sim')
    mode = LaunchConfiguration('chassis_control').perform(context)
    steering_test = LaunchConfiguration('steering_test').perform(context).lower() in ('true', '1')
    if mode not in ('independent','legacy'):
        raise ValueError('chassis_control must be independent or legacy')
    if mode == 'independent' and LaunchConfiguration('publish_wheel_tf').perform(context).lower() in ('true','1'):
        raise ValueError('Wheel odometry TF requires chassis_control:=legacy; independent uses RGB-D odometry')
    if steering_test and mode != 'independent':
        raise ValueError('Steering response test requires chassis_control:=independent')
    with open(LaunchConfiguration('actuation_config').perform(context)) as stream:
        actuation = yaml.safe_load(stream)['independent_ackermann']['ros__parameters']
    for key in ('max_speed','minimum_turning_radius','linear_acceleration','linear_deceleration'):
        actuation[key] = float(LaunchConfiguration(key).perform(context))
    camera = {key: LaunchConfiguration(key).perform(context)
              for key in ('camera_rate', 'camera_width', 'camera_height')}
    if float(camera['camera_rate']) <= 0 or min(int(camera['camera_width']), int(camera['camera_height'])) <= 0:
        raise ValueError('Camera rate and image dimensions must be positive.')
    spawn_z = '0.03'
    description = xacro.process_file(
        LaunchConfiguration('xacro_file').perform(context), mappings={
            **camera, 'chassis_control': mode, 'camera_enabled': str(not steering_test).lower(),
            **{k:str(actuation[k]) for k in ('steering_p','steering_i','steering_integral_limit',
                                           'steering_d','steering_effort')}}).toxml()
    command = ['ign', 'gazebo', '-r', '-v', '3']
    if LaunchConfiguration('gui').perform(context).lower() not in ('true', '1'):
        command.append('-s')
    command.append(LaunchConfiguration('world').perform(context))
    resource_paths = [
        os.path.dirname(share),
        os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]
    resource_path = os.pathsep.join(p for p in resource_paths if p)
    gazebo = ExecuteProcess(
        cmd=command,
        additional_env={
            'IGN_GAZEBO_RESOURCE_PATH': resource_path,
            'GZ_SIM_RESOURCE_PATH': resource_path,
        },
        output='screen')
    actions = [
        gazebo,
        RegisterEventHandler(OnProcessExit(
            target_action=gazebo, on_exit=[Shutdown(reason='Gazebo exited')])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_sim', executable='create', arguments=[
            '-world', LaunchConfiguration('world_name'), '-name', 'robot_sim',
            '-topic', 'robot_description', '-allow_renaming', 'false',
            '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
            '-z', spawn_z, '-Y', LaunchConfiguration('yaw')], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='sim_bridge',
             arguments=['--ros-args', '--disable-rosout-logs'],
             parameters=[{'config_file': os.path.join(share, 'config',
                          'bridge_independent.yaml' if mode=='independent' else 'bridge.yaml'),
                          'use_sim_time': True}], output='screen'),
        # Off by default: visual odometry will own odom -> base_footprint later.
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='wheel_tf_bridge',
             arguments=['/model/robot_sim/wheel_tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
             remappings=[('/model/robot_sim/wheel_tf', '/tf')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('publish_wheel_tf'))),
        Node(package='robot_sim', executable='cmd_vel_watchdog.py',
             parameters=[{'timeout': 0.5}],
             condition=IfCondition(str(mode=='legacy')),
             output='screen'),
        Node(package='robot_sim', executable='independent_ackermann.py',
             parameters=[{'use_sim_time': True, **actuation}],
             condition=IfCondition(str(mode=='independent' and not steering_test)), output='screen'),
    ]
    if steering_test:
        test = Node(package='robot_sim', executable='check_steering.py',
                    parameters=[actuation], output='screen')
        actions.extend([
            RegisterEventHandler(OnProcessExit(
                target_action=test, on_exit=[Shutdown(reason='Steering response test finished')])),
            test,
        ])
    return actions


def generate_launch_description():
    share = get_package_share_directory('robot_sim')
    with open(os.path.join(share,'config','actuation.yaml')) as stream:
        actuation = yaml.safe_load(stream)['independent_ackermann']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('chassis_control', default_value='independent',
                              description='independent wheel actuation with alignment, or legacy Ackermann plugin'),
        DeclareLaunchArgument('actuation_config', default_value=os.path.join(share, 'config', 'actuation.yaml')),
        DeclareLaunchArgument('steering_test', default_value='false',
                              description='Run the isolated stationary steering response test and exit'),
        *[DeclareLaunchArgument(k, default_value=str(actuation[k])) for k in
          ('max_speed','minimum_turning_radius','linear_acceleration','linear_deceleration')],
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'single_garage.sdf')),
        DeclareLaunchArgument('world_name', default_value='single_garage', description='SDF world element name'),
        DeclareLaunchArgument('xacro_file', default_value=os.path.join(share, 'urdf', 'robot_sim_compact.urdf.xacro')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('publish_wheel_tf', default_value='false',
                              description='Diagnostics only; disable when visual odometry publishes TF'),
        DeclareLaunchArgument('x', default_value='-8.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('camera_rate', default_value='60.0'),
        DeclareLaunchArgument('camera_width', default_value='1280'),
        DeclareLaunchArgument('camera_height', default_value='720'),
        OpaqueFunction(function=launch_setup),
    ])
