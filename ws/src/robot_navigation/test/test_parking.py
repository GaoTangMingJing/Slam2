"""Numbered bay goals use the ordinary navigation client and configuration."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import parking_geometry as geometry
spec=importlib.util.spec_from_file_location('bay_goal',ROOT/'scripts/park.py')
park=importlib.util.module_from_spec(spec)
spec.loader.exec_module(park)
CONFIG=yaml.safe_load((ROOT/'config/parking_bays.yaml').read_text())


@pytest.mark.parametrize('number',range(1,9))
def test_numbered_goal_matches_garage(number):
    x,y,angle=geometry.bay_target(CONFIG,number)
    side=1 if number<=4 else -1
    assert x==pytest.approx(8+[2.8,7.6,12.4,17.2][(number-1)%4])
    assert y==pytest.approx(side*6)
    assert angle==pytest.approx(-side*math.pi/2)


def test_calibration_rotates_goal_and_car_rectangle():
    target=geometry.bay_target(dict(CONFIG,world_in_map=[-3,2,math.pi/2]),1)
    assert target==pytest.approx((-9,4.8,0))
    assert len(geometry.footprint_corners(target))==4
    with pytest.raises(ValueError):geometry.bay_target(CONFIG,9)


def test_bay_command_delegates_to_ordinary_navigation(monkeypatch):
    calls=[]
    monkeypatch.setitem(sys.modules,'navigate_to',SimpleNamespace(main=lambda argv,preview: calls.append((argv,preview))))
    monkeypatch.setattr(sys,'argv',['park.py','--bay','2','--config',str(ROOT/'config/parking_bays.yaml'),'--timeout','120'])
    park.main()
    argv,preview=calls[0]
    assert argv==park.navigation_arguments(geometry.bay_target(CONFIG,2),120.0,[])
    assert preview
    assert '--x' in argv and '--yaw' in argv


def test_only_shared_navigation_profiles_remain():
    c=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())['controller_server']['ros__parameters']
    assert c['controller_plugins']==['FollowPath']
    assert c['goal_checker_plugins']==['goal_checker']
    assert 'ParkingPath' not in c and 'parking_goal_checker' not in c
    assert not (ROOT/'config/parking_planner.yaml').exists()
    assert not (ROOT/'config/parking_approach.xml').exists()
    assert 'staging_rear_y' not in CONFIG and 'path_step' not in CONFIG
