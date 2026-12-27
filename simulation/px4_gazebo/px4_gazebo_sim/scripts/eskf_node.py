#!/usr/bin/env python3
"""ROS node that runs the error-state filter on the PX4 sensor streams.

Subscribes  /mavros/imu/data                     specific force and body rates
            /mavros/global_position/raw/fix      GNSS receiver output, before PX4 filters it
Publishes   /eskf/odometry, /eskf/path
            /mavros/vision_pose/pose             only if ~drive_autopilot is true

Frames follow ROS conventions: east-north-up world, forward-left-up body. The
node never sees the simulator's true state.
"""

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, NavSatFix

from px4_gazebo_sim import so3
from px4_gazebo_sim.error_state_filter import ErrorStateFilter
from px4_gazebo_sim.geodesy import LocalFrame

MAX_STEP = 0.1          # s, longest IMU interval that is integrated
PATH_INTERVAL = 0.1     # s


class EskfNode:
    def __init__(self):
        rospy.init_node("eskf")
        self.reject_outliers = rospy.get_param("~reject_outliers", False)
        self.filter = None
        self.frame = None
        self.orientation = None
        self.last_imu = None
        self.path = Path()
        self.path.header.frame_id = "map"
        self.odometry_pub = rospy.Publisher("/eskf/odometry", Odometry, queue_size=10)
        self.path_pub = rospy.Publisher("/eskf/path", Path, queue_size=1)
        self.vision_pub = None
        if rospy.get_param("~drive_autopilot", False):
            self.vision_pub = rospy.Publisher("/mavros/vision_pose/pose", PoseStamped, queue_size=10)
        rospy.Subscriber("/mavros/imu/data", Imu, self.on_imu, queue_size=50)
        rospy.Subscriber("/mavros/global_position/raw/fix", NavSatFix, self.on_gnss, queue_size=5)

    def on_imu(self, msg):
        q = msg.orientation
        self.orientation = np.array([q.w, q.x, q.y, q.z])
        now = msg.header.stamp.to_sec()
        if self.filter is not None and self.last_imu is not None:
            a, w = msg.linear_acceleration, msg.angular_velocity
            dt = now - self.last_imu
            self.filter.predict([a.x, a.y, a.z], [w.x, w.y, w.z], min(dt, MAX_STEP))
            self.publish(msg.header.stamp)
        self.last_imu = now

    def on_gnss(self, msg):
        if msg.status.status < 0:
            return
        if self.frame is None:
            self.frame = LocalFrame(msg.latitude, msg.longitude, msg.altitude)
        position = self.frame.to_enu(msg.latitude, msg.longitude, msg.altitude)
        if self.filter is not None:
            nis, accepted = self.filter.update_position(position)
            if not accepted:
                rospy.logwarn("GNSS fix rejected, normalised innovation squared %.1f", nis)
        elif self.orientation is not None:
            # The attitude of the flight controller is used once, as a starting value
            self.filter = ErrorStateFilter(position, np.zeros(3), self.orientation,
                                           reject_outliers=self.reject_outliers)
            rospy.loginfo("Error-state filter started")

    def publish(self, stamp):
        f = self.filter
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, "map"
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = f.p
        o = pose.pose.orientation
        o.w, o.x, o.y, o.z = f.q

        odometry = Odometry()
        odometry.header, odometry.child_frame_id = pose.header, "base_link"
        odometry.pose.pose = pose.pose
        linear = odometry.twist.twist.linear          # expressed in the child frame
        linear.x, linear.y, linear.z = so3.matrix(f.q).T @ f.v
        self.odometry_pub.publish(odometry)
        if self.vision_pub is not None:
            self.vision_pub.publish(pose)

        last = self.path.poses[-1].header.stamp if self.path.poses else None
        if last is None or (stamp - last).to_sec() >= PATH_INTERVAL:
            self.path.poses.append(pose)
            self.path_pub.publish(self.path)


if __name__ == "__main__":
    EskfNode()
    rospy.spin()
