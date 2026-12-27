#!/usr/bin/env python3
"""Repeat one navigation task with a reactive planner (Tentabot heuristic or TEB).

The upstream test script only covers the learned policies. The rules here are those of its environment:
success within 0.25 m of the goal, failure when a laser range is below 0.25 m
(parameter ~collision_range), time limit of 180 s (config_tentabot_server_turtlebot3.yaml).
"""
import csv
import math
import os
import subprocess

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import SetModelState
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from sim_ready import wait_simulation
from std_srvs.srv import Empty

ROBOT = "turtlebot3_0"


class Episodes:
    def __init__(self):
        self.method = rospy.get_param("~method")
        self.start = [float(rospy.get_param("~start_" + k)) for k in ("x", "y", "yaw")]
        self.goal = (float(rospy.get_param("/goal1_x")), float(rospy.get_param("/goal1_y")))
        self.collision_range = float(rospy.get_param("~collision_range", 0.25))
        self.threshold = float(rospy.get_param("/goal_close_threshold"))
        self.time_limit = float(rospy.get_param("/time_limit"))
        self.position = None
        self.length = 0.0
        self.collision = False
        self.cmd = rospy.Publisher("/" + ROBOT + "/cmd_vel", Twist, queue_size=1)
        self.goal_pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        rospy.Subscriber("/" + ROBOT + "/odom", Odometry, self.on_odom)
        rospy.Subscriber("/" + ROBOT + "/scan", LaserScan, self.on_scan)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        if self.position is not None:
            self.length += math.hypot(p.x - self.position[0], p.y - self.position[1])
        self.position = (p.x, p.y)

    def on_scan(self, msg):
        if any(0 < r < self.collision_range for r in msg.ranges):
            self.collision = True

    def reset_robot(self):
        self.cmd.publish(Twist())
        state = ModelState()
        state.model_name = ROBOT
        state.pose.position.x, state.pose.position.y, yaw = self.start
        state.pose.orientation.z = math.sin(yaw / 2)
        state.pose.orientation.w = math.cos(yaw / 2)
        rospy.wait_for_service("/gazebo/set_model_state")
        rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)(state)
        rospy.sleep(1.0)

    def run(self):
        planner = None
        if self.method == "TEB":
            rospy.wait_for_service("/move_base/clear_costmaps")
        self.reset_robot()
        if self.method == "TEB":
            rospy.ServiceProxy("/move_base/clear_costmaps", Empty)()
            goal = PoseStamped()
            goal.header.frame_id = "world"
            goal.header.stamp = rospy.Time.now()
            goal.pose.position.x, goal.pose.position.y = self.goal
            goal.pose.orientation.w = 1.0
            self.goal_pub.publish(goal)
        else:
            planner = subprocess.Popen(["rosrun", "tentabot", "tentabot_server", "__name:=tentabot_server"],
                                       stdout=subprocess.DEVNULL)
            # The planner sleeps 2 s of wall time before its first command
            while not rospy.is_shutdown():
                try:
                    rospy.wait_for_message("/" + ROBOT + "/cmd_vel", Twist, timeout=30.0)
                    break
                except rospy.ROSException:
                    rospy.logwarn("waiting for the first command of the planner")
        self.collision, self.length = False, 0.0
        begin = rospy.get_time()
        rate = rospy.Rate(50)
        outcome = "timeout"
        while not rospy.is_shutdown() and rospy.get_time() - begin < self.time_limit:
            if math.hypot(self.position[0] - self.goal[0], self.position[1] - self.goal[1]) < self.threshold:
                outcome = "success"
                break
            if self.collision:
                outcome = "collision"
                break
            rate.sleep()
        result = [int(outcome == "success"), rospy.get_time() - begin, self.length, outcome]
        if planner is not None:
            subprocess.run(["rosnode", "kill", "tentabot_server"], stdout=subprocess.DEVNULL, check=False)
            try:
                planner.wait(timeout=10)
            except subprocess.TimeoutExpired:
                planner.kill()
        return result


def main():
    rospy.init_node("planner_episodes")
    wait_simulation()
    episodes = Episodes()
    with open(os.path.join(rospy.get_param("~out_dir"), "planner_result_log.csv"), "w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["success", "duration", "path_length", "outcome"])
        for index in range(int(rospy.get_param("~episodes"))):
            row = episodes.run()
            writer.writerow(row)
            stream.flush()
            print("planner_episodes -> episode", index, row)


if __name__ == "__main__":
    main()
