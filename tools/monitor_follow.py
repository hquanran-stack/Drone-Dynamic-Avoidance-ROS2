"""Observe synchronized Gazebo poses and physics contacts. No control output."""
import argparse
import csv
from collections import Counter
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.executors import ExternalShutdownException
from tf2_msgs.msg import TFMessage
from ros_gz_interfaces.msg import Contacts
from geometry_msgs.msg import PointStamped
from sim_robot.attitude import angles
from nav_msgs.msg import Odometry
from std_msgs.msg import String

OBS = {'dyn_box_west': (.225,.225), 'dyn_ped_west': None, 'dyn_box_doorway': (.25,.25),
       'dyn_ped_east': None, 'dyn_box_east': (.26,.22)}
CRAFT = {'tracker':'office_tracker_drone', 'target':'office_moving_target'}
ROOT = '/world/indoor_office'


def clearance(p, obstacle, shape, radius):
    # Horizontal lower bound using circumscribed drone volume. Box orientation
    # follows the simulated model. The vertical bound is conservative, too.
    a, b = p.translation, obstacle.translation
    dx, dy = a.x-b.x, a.y-b.y
    if shape is None:
        height = 1.72
        return math.hypot(max(0.,math.hypot(dx,dy)-.24),
                          max(0.,b.z-a.z,a.z-b.z-height))-radius
    q = obstacle.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = abs(dx*c+dy*s)-shape[0], abs(dy*c-dx*s)-shape[1]
    return math.sqrt(max(0,u)**2+max(0,v)**2+max(0,abs(a.z-b.z)-.475)**2)-radius


class Monitor(Node):
    def __init__(self, folder):
        super().__init__('follow_monitor')
        self.folder = folder
        self.events = (folder/'contacts.jsonl').open('w')
        self.file = (folder/'flight.csv').open('w')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['sim_s','x','y','z','target_x','target_y','target_z','range_xy',
                           'mission','guard','visual_msgs',*OBS,*['target_'+k for k in OBS],
                           'odom_s','speed_xy','roll_deg','pitch_deg','yaw_deg','yaw_rate_deg_s'])
        self.kinematics = (None,)*6
        self.create_subscription(Odometry, '/ground_truth', self.velocity, 5)
        self.last = -1.
        self.first = None
        self.last_event = {}
        self.contacts = Counter()
        self.count = Counter()
        self.mins = {}
        self.n = self.relative = self.yield_decisions = 0
        self.phase = self.guard = 'INIT'
        self.create_subscription(TFMessage, ROOT+'/dynamic_pose/info', self.snapshot, 3)
        self.create_subscription(PointStamped, '/office_demo/target_relative', self.observed, 5)
        self.create_subscription(String, '/office_demo/proximity', self.guard_change, 10)
        self.create_subscription(String, '/office_demo/mission_state', lambda m:setattr(self,'phase',m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for craft, name in CRAFT.items():
            link = 'base_link' if craft == 'tracker' else 'body'
            for i in range(3):
                topic = f'{ROOT}/model/{name}/link/{link}/sensor/{craft}_contact_{i}/contact'
                self.create_subscription(Contacts, topic, lambda m,k=craft:self.contact(k,m),100)

    def velocity(self, msg):
        stamp = msg.header.stamp
        v = msg.twist.twist
        self.kinematics = [round(x, 4) for x in (stamp.sec+stamp.nanosec*1e-9,
            math.hypot(v.linear.x, v.linear.y), *map(math.degrees,angles(msg.pose.pose.orientation)),
            math.degrees(v.angular.z))]

    def guard_change(self, m):
        if m.data.startswith('YIELD_') and not self.guard.startswith('YIELD_'):
            self.yield_decisions += 1
        self.guard = m.data

    def observed(self, m):
        self.relative += 1

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def contact(self, craft, msg):
        for contact in msg.contacts:
            t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9 or self.now()
            pair = [contact.collision1.name, contact.collision2.name]
            other = next((x.split('::')[0] for x in pair if x.split('::')[0]!=CRAFT[craft]),'unknown')
            key = craft+'/'+other
            if t-self.last_event.get(key,-1.) > .25:
                self.contacts[key] += 1
                print(json.dumps(dict(time=round(t,3),craft=craft,other=other,pair=pair)),file=self.events,flush=True)
            self.last_event[key]=t

    def snapshot(self, m):
        t = self.now()
        if t <= 0 or t-self.last < .033:
            return
        poses = {tr.child_frame_id: tr.transform for tr in m.transforms}
        if not all(k in poses for k in (*CRAFT.values(), *OBS)):
            return
        self.first = self.first or t
        self.last = t
        self.n += 1
        drone, target = [poses[k].translation for k in CRAFT.values()]
        gaps = {}
        for craft, radius in [('tracker',.37),('target',.25)]:
            for name, shape in OBS.items():
                k = craft+'/'+name
                gaps[k] = round(clearance(poses[CRAFT[craft]],poses[name],shape,radius),3)
                self.mins[k] = min(gaps[k],self.mins.get(k,math.inf))
        self.count[self.guard] += 1
        self.csv.writerow([round(t,3),*[round(v,3) for v in
            (drone.x,drone.y,drone.z,target.x,target.y,target.z,math.hypot(drone.x-target.x,drone.y-target.y))],
            self.phase,self.guard,self.relative,*gaps.values(),*self.kinematics])
        if self.n%20==1:
            self.save()

    def save(self):
        self.file.flush()
        result = dict(first_s=self.first,last_s=self.last,samples=self.n,visual_msgs=self.relative,
                      yield_intervals=self.yield_decisions,min_envelope_gaps_m=self.mins,contacts=self.contacts,guard_samples=self.count)
        tmp = self.folder/'summary.tmp'
        tmp.write_text(json.dumps(result,indent=2))
        tmp.replace(self.folder/'summary.json')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('dir',type=Path)
    args, remaining = parser.parse_known_args()
    rclpy.init(args=remaining)
    node=Monitor(args.dir)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()
