#!/usr/bin/env python3
"""Select a numbered bay and send its pose through ordinary Nav2 navigation."""
import argparse
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml
from parking_geometry import bay_target


def navigation_arguments(target, timeout, ros_args):
    x,y,heading=target
    return ['--x',str(x),'--y',str(y),'--yaw',str(heading),
            '--timeout',str(timeout),*ros_args]


def main():
    share=Path(get_package_share_directory('robot_navigation'))
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bay',type=int,choices=range(1,9))
    parser.add_argument('--list',action='store_true')
    parser.add_argument('--dry-run',action='store_true')
    parser.add_argument('--config',type=Path,default=share/'config/parking_bays.yaml')
    parser.add_argument('--world-in-map',type=float,nargs=3,metavar=('X','Y','YAW'))
    parser.add_argument('--timeout',type=float,default=300)
    args,ros_args=parser.parse_known_args()
    if not args.list and args.bay is None:
        parser.error('Select --bay 1..8, or --list')
    config=yaml.safe_load(args.config.read_text())
    if args.world_in_map is not None:
        config['world_in_map']=args.world_in_map
    for number in (range(1,9) if args.list else [args.bay]):
        target=bay_target(config,number)
        print(f'Bay {number}: navigation goal rear axle {target}',flush=True)
    if args.list or args.dry_run:
        return
    from navigate_to import main as navigate
    navigate(navigation_arguments(target,args.timeout,ros_args), preview=True, verify_parking=True)


if __name__=='__main__':
    main()
