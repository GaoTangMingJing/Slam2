"""Garage slot geometry and conservative preflight checks; no ROS dependencies."""
import math
import numpy as np


def transform_pose(pose, transform):
    x, y, yaw = pose
    tx, ty, angle = transform
    return (tx + math.cos(angle)*x - math.sin(angle)*y,
            ty + math.sin(angle)*x + math.cos(angle)*y,
            math.atan2(math.sin(yaw+angle), math.cos(yaw+angle)))


def bay_poses(config, number):
    if number not in range(1, 9):
        raise ValueError('Bay number must be 1 through 8')
    side = 1 if number <= 4 else -1
    x = config['columns_world_x'][(number-1) % 4]
    heading = -side*math.pi/2
    transform = config['world_in_map']
    stage = transform_pose((x, side*config['staging_rear_y'], heading), transform)
    parked = transform_pose((x, side*config['parked_rear_y'], heading), transform)
    if not all(math.isfinite(v) for v in (*stage, *parked)):
        raise ValueError('Non-finite parking coordinates')
    return stage, parked


def reverse_line(start, goal, step=0.1):
    if not math.isfinite(step) or step <= 0:
        raise ValueError('Path step must be positive')
    dx, dy = goal[0]-start[0], goal[1]-start[1]
    along = dx*math.cos(start[2]) + dy*math.sin(start[2])
    lateral = -dx*math.sin(start[2]) + dy*math.cos(start[2])
    heading = math.atan2(math.sin(goal[2]-start[2]), math.cos(goal[2]-start[2]))
    if along >= -0.1 or abs(lateral) > 1e-6 or abs(heading) > 1e-6:
        raise ValueError('Final parking segment must be straight behind the vehicle')
    count = max(1, math.ceil(math.hypot(dx, dy)/step))
    return [(start[0]+dx*i/count, start[1]+dy*i/count, start[2])
            for i in range(count+1)]


def footprint_corners(pose, padded=False):
    """Map/frame coordinates of the expected rear-axle-relative body rectangle."""
    rear, front, half_width = (-0.5, 2.15, 1.85) if padded else (-0.45, 2.10, 1.80)
    return [transform_pose((x, y, 0), pose)[:2]
            for x,y in [(rear,-half_width),(front,-half_width),
                        (front,half_width),(rear,half_width)]]


def footprint_blocked(data, width, height, resolution, origin, pose):
    """Check padded full rectangle against occupied/unknown grid cell centers.

    Nav2's controller continues doing its own continuous footprint checks.
    Costs here are OccupancyGrid values: 99 inflation, 100 lethal, -1 unknown.
    """
    if resolution <= 0 or len(data) != width*height:
        return 'invalid costmap'
    # Convert robot from grid frame into grid origin axes.
    ox, oy, angle = origin
    dx, dy = pose[0]-ox, pose[1]-oy
    x = math.cos(angle)*dx + math.sin(angle)*dy
    y = -math.sin(angle)*dx + math.cos(angle)*dy
    yaw = pose[2]-angle
    corners = footprint_corners((x, y, yaw), padded=True)
    xs, ys = zip(*corners)
    if min(xs) < 0 or min(ys) < 0 or max(xs) >= width*resolution or max(ys) >= height*resolution:
        return 'footprint outside costmap'
    ix0, ix1 = int(min(xs)/resolution), int(max(xs)/resolution)
    iy0, iy1 = int(min(ys)/resolution), int(max(ys)/resolution)
    xx, yy = np.meshgrid((np.arange(ix0,ix1+1)+0.5)*resolution,
                         (np.arange(iy0,iy1+1)+0.5)*resolution)
    bx = math.cos(yaw)*(xx-x) + math.sin(yaw)*(yy-y)
    by = -math.sin(yaw)*(xx-x) + math.cos(yaw)*(yy-y)
    inside = (bx >= -0.5) & (bx <= 2.15) & (np.abs(by) <= 1.85)
    costs = np.asarray(data).reshape(height,width)[iy0:iy1+1,ix0:ix1+1]
    if np.any(inside & ((costs < 0) | (costs >= 100))):
        return 'occupied or unknown cell inside vehicle footprint'
    return None
