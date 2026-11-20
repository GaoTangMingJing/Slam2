"""Recovery must not reuse a path whose controller rejected its tracking arc."""
from pathlib import Path
import xml.etree.ElementTree as ET
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('filename,planner,goal_port', [
    ('navigate_to_pose.xml', 'ComputePathToPose', 'goal'),
    ('navigate_through_poses.xml', 'ComputePathThroughPoses', 'goals'),
])
def test_control_failure_forces_fresh_plan_without_discarding_obstacles(filename, planner, goal_port):
    tree = ET.parse(ROOT / 'config' / filename)
    recovery = tree.find('.//BehaviorTree/RecoveryNode')
    assert recovery.get('number_of_retries') == '1'
    branch = recovery.find('./ReactiveFallback/Sequence')
    assert branch is not None
    assert not branch.findall('.//ClearEntireCostmap')
    assert not branch.findall('.//IsPathValid')
    assert not branch.findall('.//Wait')
    plan = branch.find(planner)
    assert plan is not None
    assert plan.get('path') == '{path}'
    assert plan.get(goal_port) == '{' + goal_port + '}'
    assert plan.get('planner_id') == 'GridBased'


def test_predicted_collision_is_not_retried_until_controller_patience_expires():
    config = yaml.safe_load((ROOT / 'config/nav2.yaml').read_text())
    server = config['controller_server']['ros__parameters']
    assert server['failure_tolerance'] == 0.0
    assert server['FollowPath']['use_collision_detection']
    assert server['FollowPath']['max_allowed_time_to_collision_up_to_carrot'] == 1.0
