#!/usr/bin/env python3
"""Spawn, list, or delete pairs of static test cars in bays 1–8."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from spawn_parked_car import create_car, wait_for_world


BAYS = range(1, 9)
CAR_OFFSETS = (('a', -1.2), ('b', 1.2))
TEST_CAR_NAMES = {
    f'parked_car_{bay}{suffix}'
    for bay in BAYS
    for suffix in ('', '_a', '_b')
}


def bay_pose(number):
    if number not in BAYS:raise ValueError('Bay must be 1..8')
    side=1 if number<=4 else -1
    return ([2.8,7.6,12.4,17.2][(number-1)%4],side*4.65,-side*math.pi/2)


def bay_cars(bay):
    x, y, yaw = bay_pose(bay)
    return [
        (f'parked_car_{bay}_{slot}', (round(x + offset, 2), y, yaw))
        for slot, offset in CAR_OFFSETS
    ]


def scene_model_names(text):
    # Read only top-level Scene.model names; ignore nested links/visuals.
    tokens=re.findall(r'"(?:\\.|[^"\\])*"|[A-Za-z_][A-Za-z_0-9]*|[{}:]',text)
    depth=0;model=False;pending=False;names=set()
    for i,token in enumerate(tokens):
        if token=='model' and depth==0:pending=True
        elif token=='{':
            depth+=1
            if depth==1:model=pending;pending=False
        elif token=='}':
            depth-=1
            if depth==0:model=False
        elif model and depth==1 and token=='name' and tokens[i+1:i+2]==[':']:
            if i+2<len(tokens) and tokens[i+2].startswith('"'):
                names.add(json.loads(tokens[i+2]))
    return names


def service(world, endpoint, request_type, response_type, request):
    command=['ign','service','-s',f'/world/{world}/{endpoint}',
             '--reqtype',request_type,'--reptype',response_type,
             '--timeout','3000','--req',request]
    try:result=subprocess.run(command,capture_output=True,text=True,timeout=5)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f'{endpoint} timed out; keep Gazebo running and unpaused') from error
    if result.returncode!=0:
        raise RuntimeError(f'{endpoint} failed: {result.stderr.strip() or result.stdout.strip()}')
    return result.stdout


def inventory(world):
    text=service(world,'scene/info','ignition.msgs.Empty','ignition.msgs.Scene','')
    names=scene_model_names(text)
    if not names:raise RuntimeError('Could not read world models; check Gazebo/world/IGN_PARTITION')
    return names


def remove_car(world, name):
    if name not in TEST_CAR_NAMES:raise ValueError('Refusing to remove a non-test model')
    reply=service(world,'remove','ignition.msgs.Entity','ignition.msgs.Boolean',
                  f'name: {json.dumps(name)} type: MODEL')
    if not re.search(r'\bdata\s*:\s*true\b',reply):
        raise RuntimeError(f'Gazebo rejected removal of {name}')


def confirm(world,name,present):
    deadline=time.monotonic()+8
    while time.monotonic()<deadline:
        if (name in inventory(world))==present:return
        time.sleep(.2)
    raise RuntimeError(f'{name}: world did not confirm {"creation" if present else "deletion"}; '
                       'check whether Gazebo is paused before retrying')


def manage(action, bays, world):
    wait_for_world(world)
    names = inventory(world)
    model = Path(get_package_share_directory('robot_sim')) / 'models/parked_car/model.sdf'
    if action == 'spawn':
        legacy_bays = [str(bay) for bay in bays if f'parked_car_{bay}' in names]
        if legacy_bays:
            selection = ' '.join(legacy_bays)
            raise RuntimeError(
                f'Old single-car models in bays {selection}. '
                f'Run parked_cars.py delete --bays {selection} before spawning pairs.'
            )

    for bay in bays:
        cars = bay_cars(bay)
        legacy = f'parked_car_{bay}'
        if action == 'spawn':
            for name, pose in cars:
                if name in names:
                    print(f'SKIP bay {bay}: {name} already exists', flush=True)
                    continue
                create_car(model, name, world, *pose)
                confirm(world, name, True)
                print(f'CREATED bay {bay}: {name}', flush=True)
        elif action == 'delete':
            for name in [name for name, _ in cars] + [legacy]:
                if name in names:
                    remove_car(world, name)
                    confirm(world, name, False)
                    print(f'DELETED bay {bay}: {name}', flush=True)
        else:
            present = [name for name, _ in cars if name in names]
            status = f'{len(present)}/2 cars ({", ".join(present) or "none"})'
            if legacy in names:
                status += f'; legacy single car {legacy}'
            print(f'Bay {bay}: {status}')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=('spawn','delete','list'))
    selection=parser.add_mutually_exclusive_group()
    selection.add_argument('--bays',type=int,nargs='+',choices=BAYS)
    selection.add_argument('--all',action='store_true')
    parser.add_argument('--world',default='single_garage')
    parser.add_argument('--dry-run',action='store_true',help='Print selection without contacting Gazebo')
    args=parser.parse_args()
    if args.action!='list' and not args.all and not args.bays:
        parser.error('Select --bays 1..8 or --all')
    bays=sorted(set(args.bays or BAYS))
    if args.dry_run:
        for bay in bays:
            for name, pose in bay_cars(bay):
                print(args.action, name, pose)
        return
    try:manage(args.action,bays,args.world)
    except (RuntimeError,KeyboardInterrupt) as error:
        parser.exit(1,f'STOPPED: {error}\nCompleted operations remain in the world; use list to inspect.\n')


if __name__=='__main__':
    main()
