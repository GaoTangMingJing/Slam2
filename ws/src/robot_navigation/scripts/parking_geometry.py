"""Numbered garage goal coordinates; no separate parking planner or controller."""
import math

CORRECTION_DISTANCE = 2.0
PARKING_POSITION_TOLERANCE = 0.1
PARKING_YAW_TOLERANCE = math.radians(5)


def transform_pose(pose, transform):
    x,y,heading=pose
    tx,ty,angle=transform
    return (tx+math.cos(angle)*x-math.sin(angle)*y,
            ty+math.sin(angle)*x+math.cos(angle)*y,
            math.atan2(math.sin(heading+angle),math.cos(heading+angle)))


def bay_target(config, number):
    if number not in range(1,9):
        raise ValueError('Bay number must be 1 through 8')
    side=1 if number<=4 else -1
    pose=(config['columns_world_x'][(number-1)%4],
          side*config['parked_rear_y'], -side*math.pi/2)
    target=transform_pose(pose,config['world_in_map'])
    if not all(math.isfinite(v) for v in target):
        raise ValueError('Non-finite target coordinates')
    return target


def parking_error(actual, target):
    dx, dy, yaw = (a - b for a, b in zip(actual, target))
    return math.hypot(dx, dy), abs(math.atan2(math.sin(yaw), math.cos(yaw)))


def correction_target(actual, target):
    # Move toward the aisle along the bay axis from the measured stop position.
    return transform_pose((CORRECTION_DISTANCE, 0.0, 0.0), (*actual[:2], target[2]))


def footprint_corners(pose):
    return [transform_pose((x,y,0),pose)[:2]
            for x,y in [(-.45,-1.8),(2.10,-1.8),(2.10,1.8),(-.45,1.8)]]
