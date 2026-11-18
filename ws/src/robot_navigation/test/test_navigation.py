"""Check that localization, freshness and vehicle limits gate motion commands."""
import importlib.util
from pathlib import Path
import sqlite3
import math
from unittest.mock import Mock

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from rtabmap_msgs.msg import OdomInfo
from std_srvs.srv import Trigger
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result


GUARD = module('guard_under_test', ROOT / 'scripts/navigation_guard.py')
LAUNCH = module('navigation_launch_under_test', ROOT / 'launch/navigation.launch.py')


def guard(monkeypatch):
    node = GUARD.NavigationGuard.__new__(GUARD.NavigationGuard)
    node.radius, node.max_speed, node.max_reverse_speed = 4.1, 1.5, 1.5
    node.localized, node.active, node.lost = True, True, False
    node.matches = 0
    node.last_odom = node.last_cloud = node.last_command = 100.0
    node.command = Twist()
    node.command.linear.x, node.command.angular.z = 1.5, 1.0
    node.startup, node.last_status = Mock(), True
    node.last_reason = None
    node.status_publisher = Mock()
    node.startup_handled = False
    node.state_request = None
    node.last_state_request = 100.0
    node.state_known = True
    node.state_client = Mock()
    node.startup.done.return_value = False
    node.publisher, node.ready_publisher, node.manager = Mock(), Mock(), Mock()
    node.get_logger = Mock(return_value=Mock())
    monkeypatch.setattr(GUARD.time, 'monotonic', lambda: 100.0)
    return node


@pytest.mark.parametrize('state', ['unlocalized', 'lost', 'stale_odom', 'stale_depth', 'stale_command'])
def test_motion_is_stopped_when_input_is_unusable(monkeypatch, state):
    node = guard(monkeypatch)
    if state == 'unlocalized':
        node.localized = False
    elif state == 'lost':
        node.lost = True
    else:
        setattr(node, {'stale_odom': 'last_odom', 'stale_depth': 'last_cloud',
                       'stale_command': 'last_command'}[state], 90.0)
    node.tick()
    output = node.publisher.publish.call_args.args[0]
    assert output.linear.x == 0 and output.angular.z == 0


@pytest.mark.parametrize('speed', [0.0, 0.45, 1.5, 2.0, -0.3, -2.0])
@pytest.mark.parametrize('yaw_rate', [-1.0, 0.0, 1.0])
def test_commands_respect_signed_speed_and_turning_radius(monkeypatch, speed, yaw_rate):
    node = guard(monkeypatch)
    node.command.linear.x, node.command.angular.z = speed, yaw_rate
    node.tick()
    output = node.publisher.publish.call_args.args[0]
    assert output.linear.x == pytest.approx(max(-1.5, min(1.5, speed)))
    assert abs(output.angular.z) <= abs(output.linear.x) / node.radius
    if speed == 0:
        assert output.angular.z == 0
    elif yaw_rate:
        assert output.angular.z == pytest.approx(math.copysign(abs(output.linear.x) / node.radius, yaw_rate))
    else:
        assert output.angular.z == 0


def test_localization_requires_two_geometrically_confirmed_poses(monkeypatch):
    node = guard(monkeypatch)
    node.localized = False
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.pose.covariance[0] = 9999.0
    node.pose(pose)
    assert not node.localized
    pose.pose.covariance[0] = 0.01
    node.pose(pose)
    assert not node.localized
    node.pose(pose)
    assert node.localized


def test_invalid_command_stops_output(monkeypatch):
    node = guard(monkeypatch)
    command = Twist()
    command.linear.x = float('nan')
    node.receive_command(command)
    node.tick()
    assert node.publisher.publish.call_args.args[0].linear.x == 0


def test_new_initial_pose_disarms_motion_until_visual_confirmation(monkeypatch):
    node = guard(monkeypatch)
    node.initial_guess(PoseWithCovarianceStamped())
    node.tick()
    assert not node.localized and node.matches == 0
    assert node.publisher.publish.call_args.args[0].linear.x == 0


def test_tracking_loss_requires_new_map_confirmation(monkeypatch):
    node = guard(monkeypatch)
    node.odometry(OdomInfo(lost=True))
    node.odometry(OdomInfo(lost=False))
    node.tick()
    assert not node.localized and node.matches == 0
    assert node.publisher.publish.call_args.args[0].linear.x == 0
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    node.pose(pose)
    assert not node.localized
    node.pose(pose)
    assert node.localized


def test_map_selection_skips_single_frame_recordings(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    maps = tmp_path / 'maps'
    maps.mkdir()
    valid, empty = maps / 'garage_valid.db', maps / 'garage_stationary.db'
    for path, count in ((valid, 3), (empty, 1)):
        with sqlite3.connect(path) as db:
            db.execute('CREATE TABLE Node (weight INTEGER)')
            db.executemany('INSERT INTO Node VALUES (?)', [(0,)] * count)
    before = valid.read_bytes()
    assert LAUNCH.choose_database('') == valid
    assert valid.read_bytes() == before
    with pytest.raises(ValueError):
        LAUNCH.choose_database(str(empty))


def test_planner_and_controller_respect_vehicle_kinematics():
    config = yaml.safe_load((ROOT / 'config/nav2.yaml').read_text())
    planner = config['planner_server']['ros__parameters']['GridBased']
    controller = config['controller_server']['ros__parameters']['FollowPath']
    assert planner['minimum_turning_radius'] >= 3.0
    assert planner['motion_model_for_search'] == 'DUBIN'
    assert controller['plugin'] == 'robot_navigation::DirectionRPP'
    assert not controller['use_rotate_to_heading']
    assert controller['allow_reversing']
    assert controller['max_robot_pose_search_dist'] == pytest.approx(10.0)
    physical_radius = 3.0
    guard = config['navigation_guard']['ros__parameters']
    assert guard['minimum_turning_radius'] == pytest.approx(physical_radius)
    assert guard['minimum_turning_radius'] < planner['minimum_turning_radius']
    smoother = config['velocity_smoother']['ros__parameters']
    assert smoother['max_velocity'][2] >= controller['desired_linear_vel'] / physical_radius
    assert not config['controller_server']['ros__parameters']['goal_checker']['stateful']


@pytest.mark.parametrize('requested,model', [('false','DUBIN'), ('true','REEDS_SHEPP'),
                                          ('TRUE','REEDS_SHEPP')])
def test_startup_reverse_selection_changes_only_normal_planner(requested, model):
    config = yaml.safe_load((ROOT / 'config/nav2.yaml').read_text())
    original_parking = yaml.safe_load((ROOT / 'config/parking_planner.yaml').read_text())
    assert LAUNCH.configure_normal_reverse(config, requested) == (model == 'REEDS_SHEPP')
    assert config['planner_server']['ros__parameters']['planner_plugins'] == ['GridBased']
    assert config['planner_server']['ros__parameters']['GridBased']['motion_model_for_search'] == model
    assert config['controller_server']['ros__parameters']['FollowPath']['allow_reversing']
    assert config['navigation_guard']['ros__parameters']['max_reverse_speed'] == 1.5
    assert original_parking['parking']['planner_server']['ros__parameters']['ParkingPlanner']['motion_model_for_search'] == 'REEDS_SHEPP'


def test_startup_reverse_selection_rejects_unknown_value():
    config = yaml.safe_load((ROOT / 'config/nav2.yaml').read_text())
    with pytest.raises(ValueError, match='allow_reverse'):
        LAUNCH.configure_normal_reverse(config, 'sometimes')


def test_goal_approach_allows_time_for_speed_smoothing():
    config = yaml.safe_load((ROOT / 'config/nav2.yaml').read_text())
    server = config['controller_server']['ros__parameters']
    controller = server['FollowPath']
    smoother = config['velocity_smoother']['ros__parameters']
    speed = controller['desired_linear_vel']
    deceleration = -smoother['max_decel'][0]
    latency = 1.0 / server['controller_frequency'] + 1.0 / smoother['smoothing_frequency']
    # At entry to a straight linear approach profile, a = v^2 / D.
    # The old 1 m range demanded 2.25 m/s² with only 0.5 m/s² available.
    assert controller['approach_velocity_scaling_dist'] >= speed**2 / deceleration + speed * latency
    # Residual creep must be stoppable inside the positional goal tolerance.
    creep = controller['min_approach_linear_velocity']
    # The pre-approach regulation must not bypass the requested moving-speed floor.
    assert controller['regulated_linear_scaling_min_speed'] >= creep
    assert creep**2 / (2 * deceleration) + creep * latency < server['goal_checker']['xy_goal_tolerance']


def test_rviz_goal_tool_has_action_panel_and_real_camera_topics():
    config = yaml.safe_load((ROOT / 'config/navigation.rviz').read_text())
    assert any(p['Class'] == 'nav2_rviz_plugins/Navigation 2' for p in config['Panels'])
    assert any(t['Class'] == 'nav2_rviz_plugins/GoalTool'
               for t in config['Visualization Manager']['Tools'])
    displays = list(config['Visualization Manager']['Displays'])
    topics = []
    while displays:
        display = displays.pop()
        displays.extend(display.get('Displays', []))
        if display.get('Class') == 'rviz_default_plugins/Image' and display.get('Enabled'):
            topics.append(display['Topic']['Value'])
    assert '/camera/color/image_raw' in topics
    assert all('/intel_realsense_r200_depth/' not in topic for topic in topics)
    assert any(d.get('Class') == 'rviz_default_plugins/Image' and d.get('Enabled')
               for d in config['Visualization Manager']['Displays'])


def test_external_rviz_start_does_not_trigger_duplicate_startup(monkeypatch):
    node = guard(monkeypatch)
    node.active = False
    node.startup = None
    node.state_request = Mock()
    node.state_request.done.return_value = True
    node.state_request.result.return_value = Trigger.Response(success=True)
    node.tick()
    assert node.active
    node.manager.call_async.assert_not_called()


def test_rviz_pause_disarms_motion(monkeypatch):
    node = guard(monkeypatch)
    node.state_request = Mock()
    node.state_request.done.return_value = True
    node.state_request.result.return_value = Trigger.Response(success=False)
    node.tick()
    assert not node.active
    assert node.publisher.publish.call_args.args[0].linear.x == 0


def test_duplicate_startup_failure_does_not_disable_guard(monkeypatch):
    node = guard(monkeypatch)
    node.startup.done.return_value = True
    node.startup.result.return_value = Mock(success=False)
    node.tick()
    assert node.active and node.startup_handled
    assert node.publisher.publish.call_args.args[0].linear.x > 0


def test_mppi_mode_preserves_global_plan_and_uses_shared_motion_limits():
    import copy
    config = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    profile = yaml.safe_load((ROOT/'config/mppi.yaml').read_text())
    global_planner = copy.deepcopy(config['planner_server'])
    assert LAUNCH.configure_controller(config, 'mppi', profile) == 'mppi'
    server = config['controller_server']['ros__parameters']
    assert server['controller_frequency'] == 1/profile['model_dt']
    assert server['FollowPath'] == server['ParkingPath']
    assert server['FollowPath'] is not server['ParkingPath']
    assert config['planner_server'] == global_planner
    assert profile['vx_max'] == -profile['vx_min']
    assert profile['visualize'] and profile['CostCritic']['consider_footprint']
    assert profile['PathAngleCritic']['forward_preference'] is False
    for change, error in [('radius','radius'),('speed','speeds'),('range','range')]:
        invalid = copy.deepcopy(profile)
        if change == 'radius': invalid['AckermannConstraints']['min_turning_r'] = .2
        if change == 'speed': invalid['vx_max'] = 2.0
        if change == 'range': invalid['prune_distance'] = 1.0
        with pytest.raises(ValueError, match=error):
            LAUNCH.configure_controller(copy.deepcopy(config), 'mppi', invalid)
    with pytest.raises(ValueError):
        LAUNCH.configure_controller(config, 'unknown', profile)


@pytest.mark.parametrize('controller', ['rpp','mppi'])
def test_rviz_routes_for_selected_controller(controller):
    config = LAUNCH.configure_displays(yaml.safe_load((ROOT/'config/navigation.rviz').read_text()), controller)
    displays = [d for group in config['Visualization Manager']['Displays'] for d in group.get('Displays', [])]
    reference = next(d for d in displays if d.get('Topic',{}).get('Value') == '/received_global_plan')
    assert reference['Enabled'] and reference['Name'].startswith(controller.upper())
    optimized = next(d for d in displays if d.get('Name') == 'MPPI Optimized Trajectory')
    assert optimized['Enabled'] == (controller == 'mppi')
    assert optimized['Namespaces'] == {'Optimal Trajectory': True, 'Candidate Trajectories': False}
    for topic in ('/lookahead_collision_arc','/lookahead_point'):
        display = next(d for d in displays if d.get('Topic',{}).get('Value') == topic)
        assert display['Enabled'] == (controller == 'rpp')
