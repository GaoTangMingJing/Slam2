#!/usr/bin/env python3
"""Inspect a completed navigation bag offline; never starts ROS nodes or sends commands."""
import argparse
import collections
import json
import math
from pathlib import Path
import sqlite3

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import yaml


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def analyze(session, output):
    wanted = {'/plan', '/navigation/status', '/navigate_to_pose/_action/status',
              '/navigate_to_pose/_action/feedback', '/cmd_vel'}
    data = collections.defaultdict(list)
    counts = {}
    for bag in sorted((session/'rosbag').glob('*.db3')):
        with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro', uri=True) as db:
            counts.update(dict(db.execute(
                'SELECT topics.name,count(messages.id) FROM topics LEFT JOIN messages '
                'ON messages.topic_id=topics.id GROUP BY topics.id')))
            topics = {i:(name,get_message(typ)) for i,name,typ in
                      db.execute('SELECT id,name,type FROM topics') if name in wanted}
            if not topics:
                continue
            query = 'SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ('
            query += ','.join(map(str, topics))+') ORDER BY timestamp'
            for tid, stamp, blob in db.execute(query):
                name, typ = topics[tid]
                data[name].append((stamp*1e-9, deserialize_message(blob, typ)))
    report = {'session':str(session), 'topic_counts':counts, 'plans':[],
              'navigation_state_changes':[], 'action_status_changes':[]}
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
    args = parser.parse_args()
    analyze(args.session,args.output)
