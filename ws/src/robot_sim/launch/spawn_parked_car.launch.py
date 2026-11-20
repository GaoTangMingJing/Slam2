"""Insert one static car into an already-running Fortress world."""
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    loader=Path(get_package_prefix('robot_sim'))/'lib/robot_sim/spawn_parked_car.py'
    return LaunchDescription([
        DeclareLaunchArgument('world_name',default_value='single_garage'),
        DeclareLaunchArgument('name',default_value='parked_car_1'),
        DeclareLaunchArgument('x',default_value='2.8',description='World x, not SLAM map x.'),
        DeclareLaunchArgument('y',default_value='4.65',description='World y of car ground-center.'),
        DeclareLaunchArgument('yaw',default_value='-1.5707963267948966',description='Radians; +X is car forward.'),
        ExecuteProcess(cmd=[str(loader),
            '--world',LaunchConfiguration('world_name'),
            '--name',LaunchConfiguration('name'),
            '--x',LaunchConfiguration('x'),'--y',LaunchConfiguration('y'),
            ['--yaw=',LaunchConfiguration('yaw')]], output='screen'),
    ])
