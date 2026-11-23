"""Numbered bay goals use the ordinary navigation client and configuration."""
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock
import xml.etree.ElementTree as ET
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
    assert y==pytest.approx(side*5.6)
    assert angle==pytest.approx(-side*math.pi/2)
    assert geometry.correction_target((x, y, 0.0), (x, y, angle)) == pytest.approx(
        (x, side * 3.6, angle))


def test_calibration_rotates_goal_and_car_rectangle():
    target=geometry.bay_target(dict(CONFIG,world_in_map=[-3,2,math.pi/2]),1)
    assert target==pytest.approx((-8.6,4.8,0))
    assert len(geometry.footprint_corners(target))==4
    with pytest.raises(ValueError):geometry.bay_target(CONFIG,9)


def test_bay_command_delegates_to_ordinary_navigation(monkeypatch):
    calls=[]
    monkeypatch.setattr(park, 'get_package_share_directory', lambda _: str(ROOT))
    monkeypatch.setitem(sys.modules,'navigate_to',SimpleNamespace(main=lambda *args, **kwargs: calls.append((args,kwargs))))
    monkeypatch.setattr(sys,'argv',['park.py','--bay','2','--config',str(ROOT/'config/parking_bays.yaml'),'--timeout','120'])
    park.main()
    (argv,), options = calls[0]
    assert argv==park.navigation_arguments(geometry.bay_target(CONFIG,2),120.0,[])
    assert options == {
        'preview': True,
        'verify_parking': True,
    }
    assert '--x' in argv and '--yaw' in argv


@pytest.mark.parametrize('offset,yaw_error,final_offset,needs_correction', [
    (.04, 2, 0, False),
    (.12, 2, .02, True),
    (.04, 8, .02, True),
    (.12, 8, .12, True),
])
def test_parking_only_corrects_excessive_measured_error(
        monkeypatch, capsys, offset, yaw_error, final_offset, needs_correction):
    import navigate_to
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time

    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    monkeypatch.setattr(navigate_to, 'Node', lambda *args, **kwargs: node)
    monkeypatch.setattr(navigate_to, 'rclpy', Mock())
    client = Mock()
    monkeypatch.setattr(navigate_to, 'ActionClient', lambda *args: client)
    monkeypatch.setattr(navigate_to, 'wait', lambda *args: None)
    initial_pose = (20.4, 5.6 + offset, -math.pi / 2 + math.radians(yaw_error))
    measurement = Mock()
    measurement.stopped_pose.side_effect = [initial_pose, (20.4, 5.6 + final_offset, -math.pi / 2)]
    monkeypatch.setattr(navigate_to, 'ParkingMeasurement', lambda node: measurement)
    goals = []

    def send(goal):
        goals.append((goal.behavior_tree, goal.pose.pose.position.y))
        assert goal.pose.pose.orientation.z == pytest.approx(-math.sqrt(0.5))
        result = Mock(result=lambda: SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
        handle = SimpleNamespace(accepted=True, get_result_async=lambda: result)
        return Mock(result=lambda: handle)

    client.send_goal_async.side_effect = send
    arguments = ['--x', '20.4', '--y', '5.6', '--yaw', str(-math.pi / 2)]
    options = {'verify_parking': True}
    navigate_to.main(arguments, **options)

    assert goals[0] == ('', 5.6)
    if needs_correction:
        assert [tree for tree, _ in goals] == ['', '', '']
        assert [y for _, y in goals] == pytest.approx([5.6, 3.6 + offset, 5.6])
        assert measurement.stopped_pose.call_count == 2
    else:
        assert len(goals) == measurement.stopped_pose.call_count == 1
    output = capsys.readouterr().out
    assert f'distance={offset:.3f} m, heading={yaw_error:.2f}°' in output
    assert 'SUCCEEDED' in output
    if needs_correction:
        assert f'Final parking error: distance={final_offset:.3f} m, heading=0.00°' in output


def test_parking_error_wraps_heading_across_pi():
    distance, error = geometry.parking_error((0.03, 0.04, math.radians(-179)),
                                             (0.0, 0.0, math.radians(179)))
    assert distance == pytest.approx(.05)
    assert math.degrees(error) == pytest.approx(2)


def test_parking_measurement_uses_fresh_stopped_sample_and_matching_tf(monkeypatch):
    import navigate_to
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry

    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 5_000_000_000
    buffer = Mock()
    transform = TransformStamped()
    transform.transform.translation.x = 20.4
    transform.transform.translation.y = 5.6
    transform.transform.rotation.z = -math.sqrt(.5)
    transform.transform.rotation.w = math.sqrt(.5)
    buffer.lookup_transform.side_effect = [navigate_to.TransformException('late TF'), transform]
    monkeypatch.setattr(navigate_to, 'Buffer', lambda **kwargs: buffer)
    monkeypatch.setattr(navigate_to, 'TransformListener', Mock())
    measurement = navigate_to.ParkingMeasurement(node)

    def check(node, predicate, timeout):
        odometry = Odometry()
        odometry.header.stamp.sec = 5
        measurement.receive_odometry(odometry)
        assert not predicate()
        odometry.header.stamp.sec = 6
        odometry.twist.twist.linear.x = .15
        assert not predicate()
        buffer.lookup_transform.assert_not_called()
        odometry.twist.twist.linear.x = .02
        assert not predicate()
        odometry.header.stamp.nanosec = 100_000_000
        assert predicate()

    monkeypatch.setattr(navigate_to, 'wait', check)
    assert measurement.stopped_pose(10) == pytest.approx((20.4, 5.6, -math.pi / 2))
    args = buffer.lookup_transform.call_args.args
    assert args[:2] == ('map', 'rear_axle_link') and args[2].nanoseconds == 6_000_000_000


def test_only_shared_navigation_profiles_remain():
    c=yaml.safe_load((ROOT/'config/nav2.yaml').read_text())['controller_server']['ros__parameters']
    assert c['controller_plugins']==['FollowPath']
    assert c['goal_checker_plugins'] == ['goal_checker']
    assert 'ParkingPath' not in c
    assert not (ROOT/'config/parking_planner.yaml').exists()
    assert not (ROOT/'config/parking_approach.xml').exists()
    assert 'alignment_distance' not in CONFIG


def test_parking_uses_default_navigation_tolerances():
    config = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    controller = config['controller_server']['ros__parameters']
    ordinary = controller['goal_checker']
    assert ordinary['plugin'] == 'nav2_controller::SimpleGoalChecker'
    assert ordinary['xy_goal_tolerance'] == .1
    assert ordinary['yaw_goal_tolerance'] == pytest.approx(math.radians(15))
    ordinary_tree = ET.parse(ROOT/'config/navigate_to_pose.xml').getroot()
    assert ordinary_tree.find('.//FollowPath').get('goal_checker_id') == 'goal_checker'
    assert geometry.PARKING_YAW_TOLERANCE == pytest.approx(math.radians(5))
