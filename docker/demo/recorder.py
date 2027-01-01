#!/usr/bin/env python3
"""Independent recorder: robot pose, pedestrians, commands, resets and plans, with simulated and wall time."""
import sys
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, Twist
from mpc_planner_msgs.msg import ObstacleArray
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

OUT = sys.argv[1]
PLAN_POINTS = 29
robot, peds, cmds, resets, plans, plan_times = [], [], [], [], [], []


def now():
    return rospy.get_time()


def on_robot(msg):
    p = msg.pose
    robot.append((msg.header.stamp.to_sec(), p.position.x, p.position.y, p.orientation.z, p.position.z, time.time()))


def on_peds(msg):
    t, received = msg.header.stamp.to_sec(), now()
    for o in msg.obstacles:
        q = o.gaussians[0].mean.poses
        # time, id, position now, predicted position after 1 step and after 29 steps, time of reception
        peds.append((t, o.id, o.pose.position.x, o.pose.position.y, q[0].pose.position.x, q[0].pose.position.y,
                     q[28].pose.position.x, q[28].pose.position.y, received))


def on_cmd(msg):
    cmds.append((now(), msg.linear.x, msg.angular.z))


def on_reset(_msg):
    resets.append((now(), time.time()))


def on_plan(msg):
    lines = [m.points for m in msg.markers if m.action == Marker.ADD and m.type == Marker.LINE_LIST and len(m.points) == 2]
    if len(lines) == PLAN_POINTS - 1:
        plans.append([(p.x, p.y) for p in [lines[0][0]] + [q[1] for q in lines]])
        plan_times.append(now())


def save():
    np.savez_compressed(OUT, robot=np.array(robot), peds=np.array(peds), cmds=np.array(cmds), resets=np.array(resets),
                        plans=np.array(plans), plan_times=np.array(plan_times))


rospy.init_node("osrr_recorder")
rospy.on_shutdown(save)
rospy.Subscriber("/robot_state", PoseStamped, on_robot, queue_size=200)
rospy.Subscriber("/pedestrian_simulator/trajectory_predictions", ObstacleArray, on_peds, queue_size=50)
rospy.Subscriber("/cmd_vel", Twist, on_cmd, queue_size=50)
rospy.Subscriber("/lmpcc/reset_environment", Empty, on_reset, queue_size=10)
rospy.Subscriber("/jackalsimulator_planner/planned_trajectory", MarkerArray, on_plan, queue_size=50)
rospy.spin()
