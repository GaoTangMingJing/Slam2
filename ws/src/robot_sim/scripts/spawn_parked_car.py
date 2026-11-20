#!/usr/bin/env python3
"""Check Fortress availability and verify ros_gz_sim's actual create response."""
import argparse
import math
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_share_directory


def wait_for_world(world, timeout=15.):
    service=f'/world/{world}/create'
    print(f'Waiting for Gazebo service {service} ...',flush=True)
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        try:
            result=subprocess.run(['ign','service','-l'],capture_output=True,text=True,timeout=3)
            if result.returncode==0 and service in result.stdout.splitlines():
                return
        except subprocess.TimeoutExpired:
            pass
        time.sleep(.2)
    raise RuntimeError(f'{service} unavailable. Start Gazebo/navigation FIRST and keep it running; '
                       'check world_name and use the same IGN_PARTITION in both terminals.')


def create_car(model, name, world, x, y, heading):
    wait_for_world(world)
    command=['ros2','run','ros_gz_sim','create','-world',world,'-name',name,
             '-allow_renaming=false','-file',str(model),'-x',str(x),'-y',str(y),
             '-z','0','-Y',str(heading)]
    try:
        result=subprocess.run(command,capture_output=True,text=True,timeout=15)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError('Create request timed out; check Gazebo is running and not paused. '
                           'Check whether the car appeared before retrying.') from error
    output=result.stdout+'\n'+result.stderr
    # Humble create returns 0 and prints OK unconditionally, even after timeout.
    for line in output.splitlines():
        if 'OK creation of entity.' not in line and line.strip():
            print(line,flush=True)
    if result.returncode!=0 or 'Requested creation of entity.' not in output or '[ERROR]' in output:
        raise RuntimeError('Gazebo did not confirm creation. Check the world is running/unpaused, '
                           'and that the instance name is not already in use.')
    print(f'CONFIRMED: Gazebo accepted creation of {name}',flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',default='single_garage')
    parser.add_argument('--name',default='parked_car_1')
    parser.add_argument('--x',type=float,default=2.8)
    parser.add_argument('--y',type=float,default=4.65)
    parser.add_argument('--yaw',type=float,default=-math.pi/2)
    args=parser.parse_args()
    if not all(math.isfinite(v) for v in (args.x,args.y,args.yaw)):
        parser.error('Pose must be finite')
    model=Path(get_package_share_directory('robot_sim'))/'models/parked_car/model.sdf'
    try:
        if not model.is_file():raise RuntimeError(f'Model not installed: {model}')
        create_car(model,args.name,args.world,args.x,args.y,args.yaw)
    except (RuntimeError,KeyboardInterrupt) as error:
        parser.exit(1,f'NOT CREATED: {error}\n')


if __name__=='__main__':
    main()
