"""Offline dynamic tests of gear changes, cancellation, rates, and actuator wiring."""
import importlib.util
import math
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from ackermann_actuation import Actuation, Limits, curvature, steering_angles, rear_wheel_speeds
from check_steering import response_metrics


def ready(direction=1, k=0.0):
    control=Actuation()
    control.direction=direction
    control.state='DRIVING'
    control.speed=direction*.5
    control.angles=steering_angles(k,control.limits)
    return control


@pytest.mark.parametrize('v',[1.5,-1.5])
@pytest.mark.parametrize('k',[-1/3,-.15,0,.15,1/3])
def test_geometry_and_both_directions_use_the_same_limits(v,k):
    l=Limits()
    a,b=steering_angles(k,l)
    assert max(abs(a),abs(b)) <= math.atan(1.6/(3-1.5))+1e-12
    left,right=rear_wheel_speeds(v,k,l)
    assert (left+right)*l.wheel_radius/2==pytest.approx(v)
    assert (right-left)*l.wheel_radius/l.track_width==pytest.approx(v*k)
    assert curvature(v,v*10,l)==pytest.approx(1/3)
    assert curvature(v,v*-10,l)==pytest.approx(-1/3)


@pytest.mark.parametrize('old_sign',[1,-1])
def test_reversal_stops_then_waits_for_both_actual_wheels(old_sign):
    c=ready(old_sign)
    intent=(-old_sign, -old_sign*.2)
    out=c.step(0,.02,(old_sign*.4,0),(0,0),old_sign*.4,intent)
    assert out.state=='BRAKING' and out.speed*old_sign>0
    assert out.angles==(0,0)
    # Commanded zero is not evidence that the actual wheels have stopped.
    c.speed=0
    out=c.step(.4,.02,intent,(0,0),old_sign*.1,intent)
    assert out.state=='BRAKING' and out.speed==0
    # Simulate deliberately stuck steering for two seconds.
    for i in range(21,121):
        out=c.step(i*.02,.02,intent,(0,0),0,intent)
        assert out.speed==0
    target=steering_angles(.2,c.limits)
    # One wheel at target is insufficient.
    out=c.step(2.42,.02,intent,(target[0],0),0,intent)
    assert out.speed==0
    assert c.alignment_blocker=='ACTUAL_ANGLE_ERROR'
    # Both wheels entering tolerance releases the start on this control tick.
    actual = (target[0], target[1] - math.radians(2.9))
    out=c.step(2.44,.02,intent,actual,0,intent)
    assert out.state=='DRIVING' and out.speed*old_sign<0
    assert abs(out.speed)==pytest.approx(c.limits.linear_acceleration*.02)


def test_neutral_cancels_pending_start_and_keeps_steering_while_stopped():
    c=Actuation()
    for i in range(60):
        out=c.step(i*.02,.02,(-1,-.2),(0,0),0)
        assert out.speed==0
    old=out.angles
    for i in range(60,100):
        # The smoother may still be reporting motion; raw zero cancels it.
        out=c.step(i*.02,.02,(-.3,-.06),old,0,(0,0))
        assert out.speed==0 and out.angles==old
    assert out.state=='IDLE'


def test_timeout_is_latched_until_neutral_and_old_smoother_direction_cannot_release():
    c=Actuation()
    desired=steering_angles(.2,c.limits)
    for i in range(252):
        out=c.step(i*.02,.02,(.1,0),desired,0,(-1,-.2))
        assert out.speed==0
    assert out.state=='ALIGNMENT_TIMEOUT'
    assert c.alignment_blocker=='WAITING_FOR_NEW_DIRECTION_COMMAND'
    out=c.step(6,.02,(-1,-.2),desired,0,(-1,-.2))
    assert out.state=='ALIGNMENT_TIMEOUT' and out.speed==0
    assert c.step(6.02,.02,(0,0),desired,0,(0,0)).state=='IDLE'


def test_steering_ramp_preserves_geometry_and_per_wheel_rate_in_both_directions():
    c=ready(k=1/3)
    for _ in range(150):
        previous=c.angles
        c.move_steering(steering_angles(-1/3,c.limits),.02)
        assert max(abs(a-b) for a,b in zip(previous,c.angles))<=.8*.02+1e-12
        k=math.tan(c.angles[0])/(1.6+1.5*math.tan(c.angles[0]))
        assert c.angles==pytest.approx(steering_angles(k,c.limits))
    assert c.angles==pytest.approx(steering_angles(-1/3,c.limits),abs=1e-5)


def test_steering_response_requires_both_wheels_to_remain_in_tolerance():
    samples = [(0.0, (0.0, 0.0)), (0.4, (.10, -.08)), (0.6, (.14, -.13)),
               (0.8, (.10, -.09)), (1.3, (.10, -.10)), (1.4, (.10, -.10))]
    settling, overshoot, error = response_metrics(samples, (0.0, 0.0), (.10, -.10), .025)
    assert (settling, overshoot, error) == pytest.approx((.8, .04, 0.0))
    unstable = samples[:-1] + [(1.4, (.14, -.10))]
    assert math.isinf(response_metrics(unstable, (0.0, 0.0), (.10, -.10), .025)[0])


@pytest.mark.parametrize('value',[math.nan,math.inf,-math.inf])
def test_invalid_command_never_moves(value):
    c=ready()
    out=c.step(0,.02,(value,0),(0,0),0)
    assert out.speed==0 and out.state=='INVALID_DATA'


def test_magnitude_controls_braking_not_velocity_sign():
    for sign in [1,-1]:
        c=ready(sign)
        old=c.speed
        out=c.step(0,.02,(sign*.1,0),(0,0),old)
        assert abs(out.speed)==pytest.approx(.5-1.5*.02)


def load_node_module():
    spec=importlib.util.spec_from_file_location('independent_node_test',ROOT/'scripts/independent_ackermann.py')
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def active_node(mod):
    n=mod.IndependentAckermann.__new__(mod.IndependentAckermann)
    n.control=ready()
    n.command=n.intent=(1,0)
    n.command_at=n.intent_at=n.feedback_at=10
    n.manual=(0,0)
    n.manual_at=-math.inf
    n.command_timeout=n.feedback_timeout=.5
    n.nav_ready=True
    n.angles=(0,0); n.speed=.5; n.previous_time=0
    n.get_clock=Mock()
    n.get_clock.return_value.now.return_value.nanoseconds=20_000_000
    n.publish=Mock()
    return n


@pytest.mark.parametrize('failure',['command','feedback','intent','not_ready'])
def test_node_watchdogs_override_an_active_alignment(failure,monkeypatch):
    mod=load_node_module()
    n=active_node(mod)
    monkeypatch.setattr(mod.time,'monotonic',lambda:10)
    if failure=='not_ready':n.nav_ready=False
    else:setattr(n,{'command':'command_at','feedback':'feedback_at','intent':'intent_at'}[failure],9)
    n.tick()
    assert n.publish.call_args.args[0].speed==0
    assert n.publish.call_args.args[0].state in ['COMMAND_STALE','FEEDBACK_STALE','INTENT_STALE','NOT_READY']


def test_manual_motion_after_navigation_stops_publishing_intent(monkeypatch):
    from geometry_msgs.msg import Twist
    mod = load_node_module()
    n = active_node(mod)
    monkeypatch.setattr(mod.time, 'monotonic', lambda: 10)
    n.intent_at = 9
    n.receive_command(Twist())
    command = Twist()
    command.linear.x = .3
    n.receive_manual(command)
    n.tick()
    assert n.publish.call_args.args[0].state == 'DRIVING'
    assert n.publish.call_args.args[0].speed > 0
    monkeypatch.setattr(mod.time, 'monotonic', lambda: 10.6)
    n.feedback_at = 10.6
    n.receive_command(Twist())
    n.tick()
    assert n.publish.call_args.args[0].state == 'INTENT_STALE'
    assert n.publish.call_args.args[0].speed == 0


def test_independent_sdf_has_exclusive_actuator_ownership_and_bridge_matches(tmp_path):
    source=ROOT/'urdf/robot_sim_compact.urdf.xacro'
    document=xacro.process_file(str(source),mappings={'chassis_control':'independent'})
    urdf=tmp_path/'robot.urdf'
    urdf.write_text(document.toxml())
    result=subprocess.run(['ign','sdf','-p',str(urdf)],
                          text=True,capture_output=True,check=True)
    model=ET.fromstring(result.stdout).find('model')
    plugins=model.findall('plugin')
    assert not any('AckermannSteering' in p.get('name','') for p in plugins)
    actuators=[p for p in plugins if 'Controller' in p.get('name','')]
    assert len(actuators)==4
    assert len({p.findtext('joint_name') for p in actuators})==4
    config = yaml.safe_load((ROOT/'config/actuation.yaml').read_text())['independent_ackermann']['ros__parameters']
    for p in actuators:
        if p.findtext('joint_name').endswith('_steering_joint'):
            assert p.findtext('use_velocity_commands')=='false'
            assert float(p.findtext('p_gain'))==config['steering_p']
            assert float(p.findtext('i_gain'))==config['steering_i']
            assert float(p.findtext('d_gain'))==config['steering_d']
            assert float(p.findtext('i_max'))==config['steering_integral_limit']
            assert float(p.findtext('i_min'))==-config['steering_integral_limit']
    bridges=yaml.safe_load((ROOT/'config/bridge_independent.yaml').read_text())
    for p in actuators:
        b=next(b for b in bridges if b['gz_topic_name']==p.findtext('topic'))
        assert b['direction']=='ROS_TO_GZ' and b['gz_type_name']=='ignition.msgs.Double'
    old=yaml.safe_load((ROOT/'config/bridge.yaml').read_text())
    for b in old:
        if b['ros_topic_name'].startswith('/camera/'):
            assert b in bridges


def test_yaml_and_geometry_defaults_agree():
    config=yaml.safe_load((ROOT/'config/actuation.yaml').read_text())['independent_ackermann']['ros__parameters']
    for key,value in vars(Limits()).items():
        assert config[key]==pytest.approx(value)


def test_timeout_logging_does_not_crash_after_info_or_on_shutdown():
    # Use the real Humble logger: its severity cache is per Python call site,
    # which a Mock logger cannot exercise.
    import rclpy.logging
    from builtin_interfaces.msg import Time
    mod=load_node_module()
    n=mod.IndependentAckermann.__new__(mod.IndependentAckermann)
    n.control=Actuation()
    n.angles=(0,0);n.speed=0;n.previous_state=None
    n.actuators=[Mock() for _ in range(4)]
    n.actual_command=n.targets=n.status=Mock()
    n.get_clock=Mock()
    n.get_clock.return_value.now.return_value.to_msg.return_value=Time()
    n.get_logger=Mock(return_value=rclpy.logging.get_logger('alignment_timeout_regression'))
    n.publish(n.control.stopped('IDLE'))
    n.publish(n.control.stopped('ALIGNING'))
    n.publish(n.control.stopped('ALIGNMENT_TIMEOUT'))
    n.publish(n.control.stopped('SHUTDOWN'))
    assert n.previous_state=='SHUTDOWN'
