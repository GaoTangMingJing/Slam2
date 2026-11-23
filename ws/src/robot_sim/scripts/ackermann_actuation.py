"""ROS-independent Ackermann kinematics and stop/align/release state machine."""
from dataclasses import dataclass
import math


def approach(current, target, maximum_change):
    return current + max(-maximum_change, min(maximum_change, target-current))


@dataclass(frozen=True)
class Limits:
    wheelbase: float = 1.6
    track_width: float = 3.0
    wheel_radius: float = 0.45
    minimum_turning_radius: float = 3.0
    max_speed: float = 1.5
    linear_acceleration: float = 0.5
    linear_deceleration: float = 1.5
    steering_rate: float = 0.8
    stopped_speed: float = 0.03
    steering_tolerance: float = math.radians(3)
    alignment_timeout: float = 5.0

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('Actuation limits must be finite and positive')
        if self.minimum_turning_radius <= self.track_width/2:
            raise ValueError('Turning radius must exceed half the track width')


def curvature(v, w, limits):
    if abs(v) < 1e-6:
        return 0.0  # Ackermann vehicles cannot spin in place.
    return max(-1/limits.minimum_turning_radius,
               min(1/limits.minimum_turning_radius, w/v))


def steering_angles(k, limits):
    return (math.atan2(limits.wheelbase*k, 1-limits.track_width*k/2),
            math.atan2(limits.wheelbase*k, 1+limits.track_width*k/2))


def rear_wheel_speeds(v, k, limits):
    return (v*(1-limits.track_width*k/2)/limits.wheel_radius,
            v*(1+limits.track_width*k/2)/limits.wheel_radius)


@dataclass(frozen=True)
class Output:
    speed: float
    curvature: float
    angles: tuple
    wheel_speeds: tuple
    state: str


class Actuation:
    """Only fresh, currently authorized velocity may cause translation.

    `request` is an optional unsmoothed navigation intent. It permits recognizing
    a reversal before the smoother crosses zero, and cancellation invalidates a
    pending start. It never authorizes a speed absent from `command`.
    """
    def __init__(self, limits=Limits()):
        self.limits = limits
        self.state = 'IDLE'
        self.speed = 0.0
        self.angles = (0.0, 0.0)
        self.target = self.angles
        self.direction = 0
        self.pending = 0
        self.since = None
        self.alignment_blocker = 'UNKNOWN'

    def stopped(self, reason):
        self.speed = 0.0
        self.pending = self.direction = 0
        self.since = None
        self.state = reason
        return self.output()

    def output(self):
        left = math.tan(self.angles[0])
        k = left/(self.limits.wheelbase+self.limits.track_width*left/2)
        return Output(self.speed, k, self.angles,
                      rear_wheel_speeds(self.speed, k, self.limits), self.state)

    def move_steering(self, desired, dt):
        # Interpolate curvature, not each wheel independently: every intermediate
        # command must still satisfy Ackermann geometry and both angle-rate limits.
        l = self.limits
        def inverse(angle):
            t = math.tan(angle)
            return t/(l.wheelbase+l.track_width*t/2)
        start,end = inverse(self.angles[0]),inverse(desired[0])
        low,high = 0.0,1.0
        for _ in range(24):
            mid = (low+high)/2
            candidate = steering_angles(start+(end-start)*mid,l)
            if max(abs(a-b) for a,b in zip(candidate,self.angles)) <= l.steering_rate*dt:
                low = mid
            else:
                high = mid
        self.angles = steering_angles(start+(end-start)*low,l)

    def step(self, now, dt, command, actual_angles, actual_speed, request=None):
        l = self.limits
        dt = max(0.0, min(dt, 0.1))
        values = (*command, *actual_angles, actual_speed, *(request or ()))
        if not all(math.isfinite(v) for v in values):
            return self.stopped('INVALID_DATA')
        intent = request if request is not None else command
        sign = 1 if intent[0] > 1e-6 else -1 if intent[0] < -1e-6 else 0
        if self.state == 'ALIGNMENT_TIMEOUT' and sign:
            return self.output()  # Neutral/cancel is required before retrying.
        if not sign:
            # Do not steer back to zero while braking or after cancellation.
            self.pending = 0
            self.since = None
            self.speed = approach(self.speed, 0.0, l.linear_deceleration*dt)
            self.state = 'IDLE' if abs(self.speed)<1e-6 else 'BRAKING'
            return self.output()
        k = curvature(*intent, l)
        desired = steering_angles(k, l)
        # A new direction (also from rest at startup) always stops and aligns.
        if sign != self.direction and self.state not in ('BRAKING', 'ALIGNING'):
            self.state = 'BRAKING'
            self.pending = sign
            self.since = now
        if self.state in ('BRAKING', 'ALIGNING'):
            if self.pending != sign:
                self.pending = sign
                self.state = 'BRAKING'
                if self.since is None:
                    self.since = now
            if self.since is None:
                self.since = now
            if now-self.since > l.alignment_timeout:
                self.stopped('ALIGNMENT_TIMEOUT')
                return self.output()
            self.speed = approach(self.speed, 0.0, l.linear_deceleration*dt)
            if abs(actual_speed)>l.stopped_speed or abs(self.speed)>1e-6:
                # Keep the outgoing steering while braking the previous gear.
                self.state = 'BRAKING'
                self.alignment_blocker = 'REAR_WHEELS_MOVING'
                return self.output()
            self.state = 'ALIGNING'
            self.speed = 0.0
            self.target = desired
            self.move_steering(self.target,dt)
            actual_error = max(abs(angle - target) for angle, target in zip(actual_angles, self.target))
            command_error = max(abs(angle - target) for angle, target in zip(self.angles, self.target))
            if max(actual_error, command_error) > l.steering_tolerance:
                self.alignment_blocker = (
                    'COMMANDED_ANGLE_RAMP' if command_error > l.steering_tolerance else 'ACTUAL_ANGLE_ERROR')
                return self.output()
            # A stale old-direction smoother command can never release a start.
            if command[0]*sign <= 1e-6:
                self.alignment_blocker = 'WAITING_FOR_NEW_DIRECTION_COMMAND'
                return self.output()
            self.direction = sign
            self.pending = 0
            self.since = None
        self.state = 'DRIVING'
        self.target = desired
        self.move_steering(self.target,dt)
        target_speed = max(-l.max_speed, min(l.max_speed, command[0]))
        if target_speed*sign < 0:
            target_speed = 0.0
        rate = l.linear_acceleration if abs(target_speed)>abs(self.speed) else l.linear_deceleration
        self.speed = approach(self.speed,target_speed,rate*dt)
        return self.output()
