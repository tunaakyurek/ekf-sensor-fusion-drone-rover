#!/usr/bin/env python3
"""Record a simulated flight as CSV files that evaluate_px4_flights.py can read.

Writes <flight>_imu.csv, <flight>_gnss.csv and <flight>_truth.csv while the
vehicle is armed and airborne. The truth comes from Gazebo and is also published
as a path for display.
"""

import csv
import os
from datetime import datetime

import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Path
from sensor_msgs.msg import Imu, NavSatFix

from px4_gazebo_sim.geodesy import LocalFrame

TRUTH_INTERVAL = 0.02    # s
COLUMNS = {
    "imu": ["time", "ax", "ay", "az", "gx", "gy", "gz"],
    "gnss": ["time", "x", "y", "z"],
    "truth": ["time", "x", "y", "z", "vx", "vy", "vz", "qw", "qx", "qy", "qz"],
}


class FlightRecorder:
    def __init__(self):
        rospy.init_node("flight_recorder")
        self.vehicle = rospy.get_param("~vehicle", "iris")
        self.folder = os.path.expanduser(rospy.get_param("~output", "~/px4_flights"))
        self.rows = {name: [] for name in COLUMNS}
        self.armed = False
        self.airborne = False
        self.start = None
        self.frame = None
        self.path = Path()
        self.path.header.frame_id = "map"
        self.path_pub = rospy.Publisher("/ground_truth/path", Path, queue_size=1)
        rospy.Subscriber("/mavros/state", State, self.on_state)
        rospy.Subscriber("/mavros/extended_state", ExtendedState, self.on_extended_state)
        rospy.Subscriber("/mavros/imu/data", Imu, self.on_imu, queue_size=50)
        rospy.Subscriber("/mavros/global_position/raw/fix", NavSatFix, self.on_gnss, queue_size=5)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_truth, queue_size=1)
        rospy.on_shutdown(self.save)

    def on_state(self, msg):
        self.armed = msg.armed

    def on_extended_state(self, msg):
        self.airborne = msg.landed_state in (ExtendedState.LANDED_STATE_IN_AIR,
                                             ExtendedState.LANDED_STATE_TAKEOFF,
                                             ExtendedState.LANDED_STATE_LANDING)

    def add(self, name, time, values):
        if not (self.armed and self.airborne):
            return False
        if self.start is None:
            self.start = time
        self.rows[name].append([time - self.start] + list(values))
        return True

    def on_imu(self, msg):
        a, w = msg.linear_acceleration, msg.angular_velocity
        self.add("imu", msg.header.stamp.to_sec(), [a.x, a.y, a.z, w.x, w.y, w.z])

    def on_gnss(self, msg):
        if msg.status.status < 0:
            return
        if self.frame is None:
            self.frame = LocalFrame(msg.latitude, msg.longitude, msg.altitude)
        self.add("gnss", rospy.get_time(),
                 self.frame.to_enu(msg.latitude, msg.longitude, msg.altitude))

    def on_truth(self, msg):
        names = [n for n in msg.name if self.vehicle in n]
        if not names:
            return
        time = rospy.get_time()
        truth = self.rows["truth"]
        if truth and time - self.start - truth[-1][0] < TRUTH_INTERVAL:
            return
        i = msg.name.index(names[0])
        p, q, v = msg.pose[i].position, msg.pose[i].orientation, msg.twist[i].linear
        if self.add("truth", time, [p.x, p.y, p.z, v.x, v.y, v.z, q.w, q.x, q.y, q.z]):
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = rospy.Time.now(), "map"
            pose.pose = msg.pose[i]
            self.path.poses.append(pose)
            self.path_pub.publish(self.path)

    def save(self):
        if not self.rows["truth"]:
            return
        os.makedirs(self.folder, exist_ok=True)
        flight = datetime.now().strftime("%Y%m%d_%H%M%S")
        for name, rows in self.rows.items():
            with open(os.path.join(self.folder, f"{flight}_{name}.csv"), "w", newline="") as handle:
                writer = csv.writer(handle, lineterminator="\n")
                writer.writerow(COLUMNS[name])
                writer.writerows([[f"{v:.5f}" for v in row] for row in rows])
        rospy.loginfo("Flight saved to %s", self.folder)


if __name__ == "__main__":
    FlightRecorder()
    rospy.spin()
