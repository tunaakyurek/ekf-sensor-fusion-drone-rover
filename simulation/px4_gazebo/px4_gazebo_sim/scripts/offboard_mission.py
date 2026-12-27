#!/usr/bin/env python3
"""Fly a square in PX4 offboard mode, then land.

Parameters: ~side (m), ~height (m), ~hold (s at each corner).
"""

import math

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

RATE = 20               # Hz; PX4 needs a steady stream of setpoints
TOLERANCE = 0.3         # m
RETRY = 5.0             # s between requests to the autopilot


class SquareMission:
    def __init__(self):
        rospy.init_node("offboard_mission")
        side = rospy.get_param("~side", 5.0)
        height = rospy.get_param("~height", 2.0)
        self.hold = rospy.get_param("~hold", 5.0)
        self.waypoints = [(0, 0, height), (side, 0, height), (side, side, height),
                          (0, side, height), (0, 0, height)]
        self.state = State()
        self.position = None
        rospy.Subscriber("/mavros/state", State, self.on_state)
        rospy.Subscriber("/mavros/local_position/pose", PoseStamped, self.on_pose)
        self.setpoint_pub = rospy.Publisher("/mavros/setpoint_position/local", PoseStamped,
                                            queue_size=10)
        rospy.wait_for_service("/mavros/cmd/arming")
        rospy.wait_for_service("/mavros/set_mode")
        self.arm = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.rate = rospy.Rate(RATE)

    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        p = msg.pose.position
        self.position = (p.x, p.y, p.z)

    def send(self, target):
        msg = PoseStamped()
        msg.header.stamp, msg.header.frame_id = rospy.Time.now(), "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = target
        msg.pose.orientation.w = 1.0
        self.setpoint_pub.publish(msg)
        self.rate.sleep()

    def start_offboard(self):
        """Stream setpoints, switch to offboard mode and arm."""
        while not rospy.is_shutdown() and (not self.state.connected or self.position is None):
            self.rate.sleep()
        for _ in range(5 * RATE):
            self.send(self.waypoints[0])
        last_request = rospy.get_time() - RETRY
        while not rospy.is_shutdown() and not (self.state.armed and self.state.mode == "OFFBOARD"):
            if rospy.get_time() - last_request >= RETRY:
                if self.state.mode != "OFFBOARD":
                    self.set_mode(custom_mode="OFFBOARD")
                else:
                    self.arm(True)
                last_request = rospy.get_time()
            self.send(self.waypoints[0])

    def run(self):
        self.start_offboard()
        for number, target in enumerate(self.waypoints, 1):
            arrived = None
            while not rospy.is_shutdown():
                self.send(target)
                if math.dist(self.position, target) > TOLERANCE:
                    arrived = None
                elif arrived is None:
                    arrived = rospy.get_time()
                elif rospy.get_time() - arrived >= self.hold:
                    break
            rospy.loginfo("Waypoint %d of %d reached", number, len(self.waypoints))
        self.set_mode(custom_mode="AUTO.LAND")
        while not rospy.is_shutdown() and self.state.armed:
            self.rate.sleep()
        rospy.loginfo("Landed")


if __name__ == "__main__":
    try:
        SquareMission().run()
    except rospy.ROSInterruptException:
        pass
