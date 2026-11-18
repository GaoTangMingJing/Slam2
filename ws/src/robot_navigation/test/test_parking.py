"""Check bay numbering, reverse direction and full-footprint preflight."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('parking_geometry', ROOT/'scripts/parking_geometry.py')
geometry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(geometry)
CONFIG = yaml.safe_load((ROOT/'config/parking_bays.yaml').read_text())


@pytest.mark.parametrize('number', range(1,9))
def test_numbered_bay_matches_world_markings_and_reverse_direction(number):
    stage, final = geometry.bay_poses(CONFIG, number)
    side = 1 if number <= 4 else -1
    assert final[0] == pytest.approx(8 + [2.8,7.6,12.4,17.2][(number-1)%4])
    assert final[1] == pytest.approx(side*6.0)
    assert stage[1] == pytest.approx(side*0.5)
    assert math.hypot(final[0]-stage[0],final[1]-stage[1]) == pytest.approx(5.5)
    # Entire prepared vehicle stays in the central aisle before reversing.
    assert all(-2.2 < y < 2.2 for x,y in geometry.footprint_corners(stage,padded=True))
    path = geometry.reverse_line(stage, final)
    for a, b in zip(path,path[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        assert dx*math.cos(a[2])+dy*math.sin(a[2]) < 0
        assert math.hypot(dx,dy) <= 0.100001
    # Entire padded body fits inside the painted 4.8 x 4.9 m bay.
    for bx, by in [(-.5,-1.85),(-.5,1.85),(2.15,-1.85),(2.15,1.85)]:
        x,y,_ = geometry.transform_pose((bx,by,0),final)
        assert abs(x-final[0]) < 2.4
        assert 2.2 < side*y < 7.1


def test_map_calibration_rotates_bay_and_straight_reverse_path():
    c = dict(CONFIG, world_in_map=[-3,2,math.pi/2])
    a,b = geometry.bay_poses(c,1)
    assert b[:2] == pytest.approx((-9.0,4.8))
    assert geometry.reverse_line(a,b)[-1] == pytest.approx(b)


def test_preflight_blocks_internal_obstacle_unknown_and_outside_map():
    grid=np.zeros((200,200),dtype=int)
    args=(200,200,.1,(-10,-10,0),(0,0,0))
    assert geometry.footprint_blocked(grid.ravel(),*args) is None
    grid[100,100]=99  # Inflation is not a full-footprint collision.
    assert geometry.footprint_blocked(grid.ravel(),*args) is None
    for value in (100,-1):
        grid[100,100]=value
        assert geometry.footprint_blocked(grid.ravel(),*args)
    assert geometry.footprint_blocked(np.zeros(40000),200,200,.1,(-10,-10,0),(10,0,0))


def test_official_parking_profiles_enable_reverse_end_to_end():
    c=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    parking=yaml.safe_load((ROOT/'config/parking_planner.yaml').read_text())
    assert c['planner_server']['ros__parameters']['planner_plugins']==['GridBased']
    assert c['planner_server']['ros__parameters']['GridBased']['motion_model_for_search']=='DUBIN'
    assert parking['parking']['planner_server']['ros__parameters']['planner_plugins']==['ParkingPlanner']
    assert parking['parking']['planner_server']['ros__parameters']['ParkingPlanner']['motion_model_for_search']=='REEDS_SHEPP'
    rpp=c['controller_server']['ros__parameters']['ParkingPath']
    assert rpp['allow_reversing'] and not rpp['use_rotate_to_heading']
    assert rpp['use_collision_detection']
    assert rpp['desired_linear_vel'] == 1.5
    assert c['velocity_smoother']['ros__parameters']['min_velocity'][0] == -1.5
    assert c['navigation_guard']['ros__parameters']['max_reverse_speed']==1.5
    tree=ET.parse(ROOT/'config/parking_approach.xml')
    assert tree.find('.//FollowPath').attrib['controller_id']=='FollowPath'
    assert tree.find('.//ComputePathToPose').attrib['planner_id']=='ParkingPlanner'
    assert tree.find('.//ComputePathToPose').attrib['server_name']=='/parking/compute_path_to_pose'


def test_failed_parking_action_does_not_leave_an_active_handle():
    sys.path.insert(0, str(ROOT/'scripts'))
    spec=importlib.util.spec_from_file_location('park', ROOT/'scripts/park.py')
    park=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(park)
    class Future:
        def __init__(self, value): self.value=value
        def done(self): return True
        def result(self): return self.value
    handle=SimpleNamespace(accepted=True,
        get_result_async=lambda: Future(SimpleNamespace(status=park.GoalStatus.STATUS_ABORTED)))
    client=SimpleNamespace(send_goal_async=lambda _: Future(handle))
    state=SimpleNamespace(ready=True, pending_goal=None, active_handle=None, result_future=None,
        wait=lambda predicate, *_args, **_kwargs: assert_done(predicate))
    with pytest.raises(RuntimeError, match='status=6'):
        park.Parking.execute(state, client, object(), 1)
    assert state.pending_goal is None
    assert state.active_handle is None
    assert state.result_future is None


def assert_done(predicate):
    assert predicate()


def test_parking_approach_uses_normal_speed_and_reverse_stop_budget():
    c=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    controller=c['controller_server']['ros__parameters']
    assert controller['FollowPath']['desired_linear_vel']==1.5
    assert controller['FollowPath']['allow_reversing']
    rpp=controller['ParkingPath']
    smoother=c['velocity_smoother']['ros__parameters']
    # Nav2 classifies reverse braking by decreasing speed magnitude, too.
    deceleration=-smoother['max_decel'][0]
    latency=1/controller['controller_frequency']+1/smoother['smoothing_frequency']
    assert rpp['approach_velocity_scaling_dist'] >= rpp['desired_linear_vel']**2/deceleration+rpp['desired_linear_vel']*latency


def test_approach_replans_instead_of_reusing_a_missed_cusp():
    tree=ET.parse(ROOT/'config/parking_approach.xml')
    assert tree.find('.//RateController').attrib['hz']=='0.5'
    assert tree.find('.//RateController/RecoveryNode/ComputePathToPose') is not None
    assert tree.find('.//IsPathValid') is None
    assert tree.find('.//FollowPath').attrib['goal_checker_id']=='goal_checker'
    c=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())['controller_server']['ros__parameters']
    assert c['goal_checker']['xy_goal_tolerance']==0.1
    assert c['goal_checker']['yaw_goal_tolerance']==0.15
    assert c['parking_goal_checker']['xy_goal_tolerance']==0.12
    assert c['parking_goal_checker']['yaw_goal_tolerance']==0.06
