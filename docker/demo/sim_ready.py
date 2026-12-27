"""Wait until Gazebo has the robot and all the pedestrians (upstream uses fixed pauses instead)."""
import time

import rospy
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetPhysicsProperties, SetPhysicsProperties
from nav_msgs.msg import Odometry
from pedsim_msgs.msg import AgentStates


def limit_speed():
    """Run Gazebo in slow motion when /gazebo_rate (physics steps per second of wall time) is below 1000."""
    rate = float(rospy.get_param("/gazebo_rate", 1000))
    if rate >= 1000:
        return
    now = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
    rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)(now.time_step, rate, now.gravity,
                                                                               now.ode_config)
    print("Gazebo limited to %.0f physics steps per second" % rate)


def wait_simulation(robot="turtlebot3_0", limit=240.0):
    begin = time.time()
    while not rospy.is_shutdown():
        try:
            agents = rospy.wait_for_message("/pedsim_simulator/simulated_agents", AgentStates, timeout=10.0)
            models = rospy.wait_for_message("/gazebo/model_states", ModelStates, timeout=10.0).name
            rospy.wait_for_message("/" + robot + "/odom", Odometry, timeout=10.0)
            if all(str(a.id) in models for a in agents.agent_states):
                print("simulation ready after %.0f s with %d agents" % (time.time() - begin,
                                                                       len(agents.agent_states)))
                limit_speed()
                return
        except rospy.ROSException:
            pass
        if time.time() - begin > limit:
            raise RuntimeError("the simulation is not complete after %.0f s" % limit)
        time.sleep(1.0)
