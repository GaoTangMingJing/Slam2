#!/usr/bin/env python3
"""Insert a temporary simulated box, verify RGB-D detection and navigate around it.

Requires a fresh default-spawn navigation simulation, isolated from other sessions.
The inserted model is removed on completion or failure.
"""
import argparse
import json
import math
from pathlib import Path
import subprocess

import numpy as np
import rclpy

from validate_navigation import NavigationCheck


MODEL = 'slam2_navigation_validation_box'
CENTER = np.array([16.0, 0.0])  # map frame; Gazebo world x=8
BOX = CENTER + np.array([[-0.5,-0.5], [0.5,-0.5], [0.5,0.5], [-0.5,0.5]])
FOOTPRINT = np.array([[-0.45,-1.8], [2.1,-1.8], [2.1,1.8], [-0.45,1.8]])


def service(name, req_type, request):
    result = subprocess.run(['ign', 'service', '-s', f'/world/single_garage/{name}',
                             '--reqtype', req_type, '--reptype', 'ignition.msgs.Boolean',
                             '--timeout', '5000', '--req', request],
                            capture_output=True, text=True, timeout=10, check=True)
    if 'data:true' not in result.stdout.replace(' ', '').replace('\n', ''):
        raise RuntimeError(f'Gazebo {name} failed: {result.stdout} {result.stderr}')


def separation(a, b):
    # Separating-axis intersection, then exact vertex-to-edge distance.
    overlap = True
    for polygon in (a, b):
        for edge in np.roll(polygon,-1,axis=0)-polygon:
            axis = np.array([-edge[1],edge[0]])
            if np.max(a@axis) < np.min(b@axis) or np.max(b@axis) < np.min(a@axis):
                overlap = False
    if overlap:
        return 0.0
    minimum = math.inf
    for points, polygon in ((a,b),(b,a)):
        for p in points:
            for start, end in zip(polygon, np.roll(polygon,-1,axis=0)):
                edge = end-start
                t = np.clip(np.dot(p-start,edge)/np.dot(edge,edge),0,1)
                minimum = min(minimum,float(np.linalg.norm(p-(start+t*edge))))
    return minimum


class ObstacleCheck(NavigationCheck):
    def __init__(self):
        self.observed = False
        self.minimum_clearance = math.inf
        self.collisions = 0
        super().__init__()

    def grid(self, msg):
        super().grid(msg)
        x = int((CENTER[0]-msg.info.origin.position.x)/msg.info.resolution)
        y = int((CENTER[1]-msg.info.origin.position.y)/msg.info.resolution)
        if 0 <= x < msg.info.width and 0 <= y < msg.info.height:
            data = np.asarray(msg.data).reshape(msg.info.height,msg.info.width)
            area = data[max(0,y-2):y+3,max(0,x-2):x+3]
            self.observed |= bool(np.any(area >= 99))

    def ground_truth(self, msg):
        super().ground_truth(msg)
        _, x, y, heading = self.truth[-1]
        rotation = np.array([[math.cos(heading),-math.sin(heading)],
                             [math.sin(heading),math.cos(heading)]])
        polygon = FOOTPRINT@rotation.T + [x,y]
        clearance = separation(polygon,BOX)
        self.minimum_clearance = min(self.minimum_clearance,clearance)
        self.collisions += int(clearance <= 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path('docs/validation/navigation_obstacle'))
    args = parser.parse_args()
    rclpy.init()
    node = ObstacleCheck()
    created = False
    try:
        node.wait(lambda: node.ready and bool(node.truth) and node.client.server_is_ready(),90)
        assert np.linalg.norm(np.array(node.truth[-1][1:3])-[-0.8,0]) < 0.15, 'Fresh default spawn required'
        sdf = (f'<sdf version="1.9"><model name="{MODEL}"><static>true</static>'
               '<pose>8 0 0.7 0 0 0</pose><link name="box">'
               '<collision name="collision"><geometry><box><size>1 1 1.4</size></box></geometry></collision>'
               '<visual name="visual"><geometry><box><size>1 1 1.4</size></box></geometry>'
               '<material><ambient>0.9 0.15 0.05 1</ambient><diffuse>0.9 0.15 0.05 1</diffuse></material>'
               '</visual></link></model></sdf>')
        service('create','ignition.msgs.EntityFactory','sdf: '+json.dumps(sdf)+' allow_renaming: false')
        created = True
        print('Inserted new obstacle absent from the saved map: map (16,0), 1x1x1.4 m',flush=True)
        node.goal(22.0,0.0,0.0,timeout=240)
        node.save(args.output)
        report = {'obstacle_detected_in_global_costmap': node.observed,
                  'minimum_full_footprint_clearance_m': node.minimum_clearance,
                  'footprint_overlap_samples': node.collisions,
                  'maximum_truth_lateral_displacement_m': float(np.max(np.abs(np.array(node.truth)[:,2])))}
        (args.output/'obstacle_report.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2),flush=True)
        assert node.observed and node.collisions == 0 and node.minimum_clearance > 0.05, report
        assert report['maximum_truth_lateral_displacement_m'] > 2.0, report
    finally:
        if node.truth:
            args.output.mkdir(parents=True,exist_ok=True)
            partial = {'obstacle_detected_in_global_costmap': node.observed,
                       'minimum_full_footprint_clearance_m': node.minimum_clearance,
                       'footprint_overlap_samples': node.collisions,
                       'tracking_lost_messages': node.lost,
                       'goals': node.results}
            (args.output/'last_observation.json').write_text(json.dumps(partial,indent=2)+'\n')
            np.savetxt(args.output/'truth.csv',np.asarray(node.truth),delimiter=',',header='sim_time,map_rear_x,map_rear_y,yaw')
        if created:
            service('remove','ignition.msgs.Entity',f'name: "{MODEL}" type: MODEL')
            print('Removed validation obstacle',flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
