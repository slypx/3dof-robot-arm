#!/usr/bin/env python3
import os, random, math, rospy, rospkg
from std_srvs.srv import Trigger, TriggerResponse
from gazebo_msgs.srv import DeleteModel, SpawnModel
from geometry_msgs.msg import Pose, Point, Quaternion
from visualization_msgs.msg import Marker, MarkerArray

PKG = 'my_robot_moveit'
WORLD_FRAME = 'world'
RNG_X = (0.18, 0.50); RNG_Y = (-0.35, 0.35); MIN_SEP = 0.14
Z_10CM = 0.05; Z_4CM = 0.125
CUBE10 = ('models/cube_10cm/model.sdf', (0.10, 0.10, 0.10))
CUBE4  = ('models/cube_4cm/model.sdf',  (0.04, 0.04, 0.04))
NAMES = ['cube_a','cube_b','object']

def load(rel): return open(os.path.join(rospkg.RosPack().get_path(PKG), rel)).read()
def rand_xy(placed):
    for _ in range(200):
        x = random.uniform(*RNG_X); y = random.uniform(*RNG_Y)
        if all(math.hypot(x-px, y-py) >= MIN_SEP for px,py in placed): return x,y
    return 0.30,0.0

def marker(mid, xyz, scale, rgba):
    m = Marker(); m.header.frame_id = WORLD_FRAME; m.ns='scene'; m.id=mid
    m.type=Marker.CUBE; m.action=Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = xyz
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = scale
    m.color.r, m.color.g, m.color.b, m.color.a = rgba
    return m

class Node:
    def __init__(self):
        rospy.wait_for_service('/gazebo/delete_model')
        rospy.wait_for_service('/gazebo/spawn_sdf_model')
        self.del_srv = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
        self.spawn_srv = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        self.pub = rospy.Publisher('/scene/markers', MarkerArray, queue_size=1, latch=True)
        self.sdf10, self.sdf4 = load(CUBE10[0]), load(CUBE4[0])
        rospy.Service('/scene/reset', Trigger, self.reset)
        rospy.loginfo("scene_reset ready (/scene/reset)")

    def delete(self, n):
        try: self.del_srv(n)
        except: pass

    def spawn(self, name, sdf, x,y,z):
        p = Pose(position=Point(x,y,z), orientation=Quaternion(w=1.0))
        self.spawn_srv(name=name, xml=sdf, robot_namespace='', initial_pose=p, reference_frame=WORLD_FRAME)

    def reset(self, _):
        for n in NAMES: self.delete(n)
        placed=[]; x1,y1=rand_xy(placed); placed.append((x1,y1)); self.spawn('cube_a',self.sdf10,x1,y1,Z_10CM)
        x2,y2=rand_xy(placed); placed.append((x2,y2)); self.spawn('cube_b',self.sdf10,x2,y2,Z_10CM)
        x3,y3=rand_xy(placed); placed.append((x3,y3)); self.spawn('object',self.sdf4, x3,y3,Z_4CM)
        ma = MarkerArray()
        ma.markers += [
          marker(1,(x1,y1,Z_10CM), CUBE10[1], (0.1,0.8,0.1,0.7)),
          marker(2,(x2,y2,Z_10CM), CUBE10[1], (0.1,0.1,0.8,0.7)),
          marker(3,(x3,y3,Z_4CM),  CUBE4[1],  (0.9,0.1,0.1,0.9)),
        ]
        self.pub.publish(ma)
        msg=f"cube_a({x1:.2f},{y1:.2f}), cube_b({x2:.2f},{y2:.2f}), object({x3:.2f},{y3:.2f})"
        return TriggerResponse(success=True, message=msg)

if __name__=='__main__':
    rospy.init_node('scene_reset'); Node(); rospy.spin()

