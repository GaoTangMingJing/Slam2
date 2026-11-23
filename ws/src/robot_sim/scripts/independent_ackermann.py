#!/usr/bin/env python3
"""Independent wheel actuation with measured steering alignment before reversing."""
import math
import time
from dataclasses import fields

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from ackermann_actuation import Actuation, Limits


class IndependentAckermann(Node):
    def __init__(self):
        super().__init__('independent_ackermann')
        defaults = Limits()
        limits = Limits(**{f.name: float(self.declare_parameter(
            f.name,getattr(defaults,f.name)).value) for f in fields(Limits)})
        self.control = Actuation(limits)
        self.command_timeout = float(self.declare_parameter('command_timeout', .5).value)
        self.feedback_timeout = float(self.declare_parameter('feedback_timeout', .5).value)
        period = float(self.declare_parameter('control_period', .02).value)
        if any(not math.isfinite(v) or v<=0 for v in
               (self.command_timeout,self.feedback_timeout,period)):
            raise ValueError('Timeouts and control period must be finite and positive')
        self.command = self.intent = self.manual = (0.0,0.0)
        self.command_at = self.intent_at = self.manual_at = self.feedback_at = -math.inf
        self.nav_ready = None
        self.angles = (0.0,0.0)
        self.speed = 0.0
        self.previous_time = None
        self.previous_state = None
        self.actuators = [self.create_publisher(Float64,'/chassis/'+name,10) for name in
                          ('front_left_angle','front_right_angle','rear_left_speed','rear_right_speed')]
        self.actual_command = self.create_publisher(Twist,'/sim/cmd_vel',10)
        self.targets = self.create_publisher(JointState,'/chassis/steering_target',10)
        self.status = self.create_publisher(String,'/chassis/status',10)
        self.subs = [
            self.create_subscription(Twist,'/cmd_vel',self.receive_manual,10),
            self.create_subscription(Twist,'/navigation/cmd_vel_guarded',self.receive_command,10),
            self.create_subscription(Twist,'/navigation/cmd_vel_raw',self.receive_intent,10),
            self.create_subscription(JointState,'/joint_states',self.receive_feedback,qos_profile_sensor_data),
            self.create_subscription(Bool,'/navigation/ready',self.receive_ready,10),
        ]
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(period,self.tick,clock=self.wall_clock)

    def receive_ready(self,msg):
        self.nav_ready = msg.data

    def receive_command(self,msg):
        self.command = (msg.linear.x,msg.angular.z)
        self.command_at = time.monotonic()

    def receive_manual(self, msg):
        self.manual = (msg.linear.x, msg.angular.z)
        self.manual_at = time.monotonic()

    def receive_intent(self,msg):
        self.intent = (msg.linear.x,msg.angular.z)
        self.intent_at = time.monotonic()

    def receive_feedback(self,msg):
        positions = dict(zip(msg.name,msg.position))
        velocities = dict(zip(msg.name,msg.velocity))
        try:
            angles = tuple(positions[n] for n in
                           ('front_left_steering_joint','front_right_steering_joint'))
            speed = self.control.limits.wheel_radius * sum(velocities[n] for n in
                         ('rear_left_wheel_joint','rear_right_wheel_joint'))/2
        except KeyError:
            return
        if all(math.isfinite(v) for v in (*angles,speed)):
            self.angles,self.speed = angles,speed
            self.feedback_at = time.monotonic()

    def tick(self):
        wall = time.monotonic()
        now = self.get_clock().now().nanoseconds*1e-9
        dt = 0.0 if self.previous_time is None else now-self.previous_time
        self.previous_time = now
        if dt<0:
            output = self.control.stopped('CLOCK_RESET')
        elif wall-self.feedback_at > self.feedback_timeout:
            output = self.control.stopped('FEEDBACK_STALE')
        elif wall-self.manual_at <= self.command_timeout:
            output = self.control.step(now, dt, self.manual, self.angles, self.speed)
        elif self.nav_ready is False:
            output = self.control.stopped('NOT_READY')
        elif wall-self.command_at > self.command_timeout:
            output = self.control.stopped('COMMAND_STALE')
        elif wall-self.intent_at > self.command_timeout:
            output = self.control.stopped('INTENT_STALE')
        else:
            output = self.control.step(now,dt,self.command,self.angles,self.speed,self.intent)
        self.publish(output)

    def publish(self,output):
        for publisher,value in zip(self.actuators,(*output.angles,*output.wheel_speeds)):
            publisher.publish(Float64(data=float(value)))
        command = Twist()
        command.linear.x = output.speed
        command.angular.z = output.speed*output.curvature
        self.actual_command.publish(command)
        target = JointState()
        target.header.stamp = self.get_clock().now().to_msg()
        target.name = ['front_left_steering_joint','front_right_steering_joint']
        target.position = list(output.angles)
        self.targets.publish(target)
        self.status.publish(String(data=output.state))
        if output.state != self.previous_state:
            # Humble caches logging severity by call site. Keep ERROR and INFO
            # on different source lines instead of calling a variable logger.
            if output.state=='ALIGNMENT_TIMEOUT':
                target = self.control.target
                self.get_logger().error(
                    'Chassis: ALIGNMENT_TIMEOUT; last blocker=%s, target L/R=%.2f/%.2f deg, '
                    'sent L/R=%.2f/%.2f deg, actual L/R=%.2f/%.2f deg, rear speed=%.3f m/s; '
                    'cancel the goal or send zero before retrying' %
                    (self.control.alignment_blocker, math.degrees(target[0]),math.degrees(target[1]),
                     math.degrees(output.angles[0]), math.degrees(output.angles[1]),
                     math.degrees(self.angles[0]),math.degrees(self.angles[1]),self.speed))
            else:
                self.get_logger().info('Chassis: '+output.state)
            self.previous_state = output.state


def main():
    rclpy.init()
    node = IndependentAckermann()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish(node.control.stopped('SHUTDOWN'))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
