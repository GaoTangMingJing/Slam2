#!/usr/bin/env python3
"""Inspect a completed navigation bag offline; never starts ROS nodes or sends commands."""
import argparse
import collections
import json
import math
from pathlib import Path
import sqlite3
import struct

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml


# The default Gazebo spawn (-8, 0) is the map origin.
DEFAULT_WORLD_TO_MAP = (8.0, 0.0, 0.0)
OdomQuality = collections.namedtuple('OdomQuality', ('lost', 'matches', 'inliers'))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_odom_quality(blob):
    """Read the Humble OdomInfo prefix without converting feature arrays to Python."""
    byte_order = {b'\x00\x00': '>', b'\x00\x01': '<'}.get(blob[:2])
    if byte_order is None:
        raise ValueError('Expected a ROS 2 CDR OdomInfo message.')
    # After the 4-byte CDR header, std_msgs/Header stores stamp and frame_id.
    # The frame_id length includes the terminating NUL. Align relative to the CDR payload.
    frame_id_length, = struct.unpack_from(byte_order + 'I', blob, 12)
    lost_offset = 16 + frame_id_length
    count_offset = (lost_offset + 4) & ~3
    lost, = struct.unpack_from('?', blob, lost_offset)
    matches, inliers = struct.unpack_from(byte_order + 'ii', blob, count_offset)
    return OdomQuality(lost, matches, inliers)


def localization_metrics(data, world_to_map):
    feedback = data['/navigate_to_pose/_action/feedback']
    truth = data['/sim/ground_truth']
    odometry = data['/rtabmap/odom_info']
    if not feedback or not truth or not odometry:
        raise ValueError('Localization metrics need navigation feedback, ground truth and RGB-D odom_info.')

    rear_axle = next((tf.transform.translation for _, msg in data['/tf_static']
                      for tf in msg.transforms if tf.header.frame_id == 'base_footprint'
                      and tf.child_frame_id == 'rear_axle_link'), None)
    if rear_axle is None:
        raise ValueError('The recording is missing the static base_footprint to rear_axle_link transform.')

    truth_poses = {}
    for _, msg in truth:
        if msg.header.frame_id != 'world' or msg.child_frame_id != 'base_footprint':
            raise ValueError('Expected ground truth for base_footprint in world.')
        pose = msg.pose.pose
        truth_poses[stamp_ns(msg.header.stamp)] = (pose.position.x, pose.position.y, yaw(pose.orientation))
    truth_times = np.array(sorted(truth_poses), dtype=np.int64)
    if len(truth_times) < 2:
        raise ValueError('At least two ground truth timestamps are needed.')
    truth_x, truth_y, truth_yaw = np.array([truth_poses[t] for t in truth_times]).T

    goal_times = collections.defaultdict(list)
    estimates = {}
    for recorded_time, msg in feedback:
        goal_times[bytes(msg.goal_id.uuid)].append(recorded_time)
        pose = msg.feedback.current_pose
        if pose.header.frame_id == 'map':
            estimates[stamp_ns(pose.header.stamp)] = (pose.pose.position.x, pose.pose.position.y)
    times = np.array(sorted(estimates), dtype=np.int64)
    in_range = times[(times >= truth_times[0]) & (times <= truth_times[-1])]
    right = np.searchsorted(truth_times, in_range, side='right').clip(1, len(truth_times) - 1)
    # Skip recordings with no truth near the pose instead of extrapolating through gaps.
    paired = in_range[(truth_times[right] - truth_times[right - 1]) <= 200_000_000]
    if not len(paired):
        raise ValueError('No map-frame navigation poses overlap the ground truth timestamps.')

    x = np.interp(paired, truth_times, truth_x)
    y = np.interp(paired, truth_times, truth_y)
    heading = np.interp(paired, truth_times, np.unwrap(truth_yaw))
    x += np.cos(heading) * rear_axle.x - np.sin(heading) * rear_axle.y
    y += np.sin(heading) * rear_axle.x + np.cos(heading) * rear_axle.y
    offset_x, offset_y, angle_deg = world_to_map
    angle = math.radians(angle_deg)
    map_x = math.cos(angle) * x - math.sin(angle) * y + offset_x
    map_y = math.sin(angle) * x + math.cos(angle) * y + offset_y
    estimated_x, estimated_y = np.array([estimates[t] for t in paired]).T
    errors = np.hypot(estimated_x - map_x, estimated_y - map_y)

    windows = [(min(stamps), max(stamps)) for stamps in goal_times.values()]
    frames = [msg for t, msg in odometry if any(start <= t <= end for start, end in windows)]
    matched = [msg for msg in frames if msg.matches > 0]
    inliers = [msg.inliers for msg in matched]
    ratios = [100 * msg.inliers / msg.matches for msg in matched]
    return {
        'world_to_map_x_y_yaw_deg': world_to_map,
        'goals_with_feedback': len(goal_times),
        'position_samples': len(errors),
        'position_samples_without_truth': len(estimates) - len(errors),
        'position_p95_m': float(np.percentile(errors, 95)),
        'position_max_m': float(np.max(errors)),
        'visual_odometry_frames': len(frames),
        'frames_with_matches': len(matched),
        'lost_frames': sum(msg.lost for msg in frames),
        'inliers_median': float(np.median(inliers)) if matched else None,
        'inliers_p10': float(np.percentile(inliers, 10)) if matched else None,
        'inlier_ratio_median_pct': float(np.median(ratios)) if matched else None,
    }


def analyze(session, output, world_to_map=DEFAULT_WORLD_TO_MAP):
    wanted = {'/plan', '/navigation/status', '/navigate_to_pose/_action/status',
              '/navigate_to_pose/_action/feedback', '/cmd_vel', '/sim/ground_truth',
              '/rtabmap/odom_info', '/tf_static'}
    data = collections.defaultdict(list)
    counts = {}
    for bag in sorted((session/'rosbag').glob('*.db3')):
        with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro', uri=True) as db:
            counts.update(dict(db.execute(
                'SELECT topics.name,count(messages.id) FROM topics LEFT JOIN messages '
                'ON messages.topic_id=topics.id GROUP BY topics.id')))
            topics = {i:(name,typ) for i,name,typ in
                      db.execute('SELECT id,name,type FROM topics') if name in wanted}
            if not topics:
                continue
            message_types = {typ: get_message(typ) for _, typ in topics.values()
                             if typ != 'rtabmap_msgs/msg/OdomInfo'}
            query = 'SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ('
            query += ','.join(map(str, topics))+') ORDER BY timestamp'
            for tid, stamp, blob in db.execute(query):
                name, typ = topics[tid]
                msg = (read_odom_quality(blob) if typ == 'rtabmap_msgs/msg/OdomInfo'
                       else deserialize_message(blob, message_types[typ]))
                data[name].append((stamp*1e-9, msg))
    report = {'session':str(session), 'topic_counts':counts, 'plans':[],
              'navigation_state_changes':[], 'action_status_changes':[]}
    try:
        report['localization_metrics'] = localization_metrics(data, world_to_map)
    except ValueError as error:
        report['localization_metrics_unavailable'] = str(error)
    last = None
    for t, msg in data['/navigation/status']:
        if msg.data != last:
            report['navigation_state_changes'].append([t,msg.data])
            last = msg.data
    last = None
    for t, msg in data['/navigate_to_pose/_action/status']:
        statuses = [s.status for s in msg.status_list]
        if statuses != last:
            report['action_status_changes'].append([t,statuses])
            last = statuses
    trajectory = []
    for t, msg in data['/navigate_to_pose/_action/feedback']:
        pose = msg.feedback.current_pose.pose
        trajectory.append([t,pose.position.x,pose.position.y,yaw(pose.orientation)])
    output.mkdir(parents=True,exist_ok=True)
    fig, ax = plt.subplots(figsize=(10,6))
    config = yaml.safe_load((session/'map.yaml').read_text())
    image = np.array(Image.open(session/'map.pgm'))
    x,y,_ = config['origin']; res = config['resolution']
    ax.imshow(image,cmap='gray',vmin=0,vmax=255,
              extent=[x,x+image.shape[1]*res,y,y+image.shape[0]*res])
    all_points = []
    for t, msg in data['/plan']:
        points = np.array([[p.pose.position.x,p.pose.position.y] for p in msg.poses])
        if not len(points):
            continue
        all_points.extend(points.tolist())
        report['plans'].append({'sim_time':t,'points':len(points),
                                'start':points[0].tolist(),'goal':points[-1].tolist(),
                                'length_m':float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())})
        ax.plot(points[:,0],points[:,1],'--',alpha=.7,label=f'Plan at {t:.1f}s')
    if trajectory:
        tr = np.array(trajectory)
        np.savetxt(output/'rear_axle_trajectory.csv',tr,delimiter=',',
                   header='sim_time,map_x,map_y,map_yaw')
        ax.plot(tr[:,1],tr[:,2],color='blue',label='Localized rear axle')
        ax.plot(tr[-1,1],tr[-1,2],'rx',markersize=10)
        report['last_localized_rear_axle'] = tr[-1].tolist()
        all_points.extend(tr[:,1:3].tolist())
    if all_points:
        p = np.array(all_points)
        ax.set_xlim(p[:,0].min()-3,p[:,0].max()+3)
        ax.set_ylim(p[:,1].min()-4,p[:,1].max()+4)
    ax.set_aspect('equal'); ax.set_xlabel('Map x (m)'); ax.set_ylabel('Map y (m)')
    ax.set_title(session.name); ax.legend(loc='best'); fig.tight_layout()
    fig.savefig(output/'paths.png',dpi=150); plt.close(fig)
    (output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='topic_counts'},indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--world-to-map', type=float, nargs=3, metavar=('X_M', 'Y_M', 'YAW_DEG'),
                        default=DEFAULT_WORLD_TO_MAP,
                        help='Override the planar transform from Gazebo world to map (default: 8 0 0).')
    args = parser.parse_args()
    analyze(args.session, args.output, args.world_to_map)
