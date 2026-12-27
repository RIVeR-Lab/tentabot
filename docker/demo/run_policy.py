#!/usr/bin/env python3
"""Run the upstream scripts/tentabot_drl/tentabot_drl_testing.py unchanged.

Two things are added from outside: the simulated and wall time of every step are written to step_times.csv,
and the fixed wall-clock pause of 0.15 s per step (turtlebot3_env.py, move_base) can be changed with the
parameter ~step_sleep for computers where Gazebo runs slower than on the authors' computer.
"""
import csv
import os
import runpy
import sys
import time

import rospkg
import rospy
from openai_ros.robot_envs import turtlebot3_env
from sim_ready import wait_simulation

_wall_sleep = time.sleep
_times = []


class _Clock:
    """Stand-in for the time module inside turtlebot3_env."""

    def __getattr__(self, name):
        return getattr(time, name)

    @staticmethod
    def sleep(seconds):
        pause = rospy.get_param("/tentabot_drl_testing/step_sleep", 0.15) if seconds == 0.15 else seconds
        sim0, wall0 = rospy.get_time(), time.time()
        _wall_sleep(pause)
        _times.append((sim0, rospy.get_time() - sim0, time.time() - wall0))


def main():
    rospy.init_node("tentabot_drl_testing", anonymous=True, log_level=rospy.WARN)  # same call as upstream
    wait_simulation()
    turtlebot3_env.time = _Clock()
    package = rospkg.RosPack().get_path("tentabot")
    out = os.path.normpath(os.path.join(package, rospy.get_param("/drl_data_path")))
    scripts = os.path.join(package, "scripts/tentabot_drl")
    sys.path.insert(0, scripts)  # as if the script were started directly: the models need its neighbours
    try:
        runpy.run_path(os.path.join(scripts, "tentabot_drl_testing.py"), run_name="__main__")
    finally:
        with open(os.path.join(out, "step_times.csv"), "w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["sim_start", "sim_dt", "wall_dt"])
            writer.writerows(_times)


if __name__ == "__main__":
    main()
