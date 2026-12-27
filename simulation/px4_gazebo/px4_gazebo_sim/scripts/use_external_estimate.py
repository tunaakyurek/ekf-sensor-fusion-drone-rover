#!/usr/bin/env python3
"""Let PX4 navigate on the error-state filter instead of its own GNSS fusion.

Switches GNSS off and external vision position on in PX4's EKF2. Heading and
height stay with the magnetometer and the barometer. Supports the parameter names
of PX4 1.14 and those of earlier versions.
"""

import rospy
from mavros_msgs.msg import ParamValue
from mavros_msgs.srv import ParamGet, ParamPull, ParamSet

SETTINGS_1_14 = {"EKF2_EV_CTRL": 1,      # bit 0: horizontal position
                 "EKF2_GPS_CTRL": 0,     # no GNSS
                 "EKF2_HGT_REF": 0}      # barometer
SETTINGS_OLDER = {"EKF2_AID_MASK": 8,    # bit 3: vision position; GNSS bit cleared
                  "EKF2_HGT_MODE": 0}    # barometer


def main():
    rospy.init_node("use_external_estimate")
    for name in ("pull", "get", "set"):
        rospy.wait_for_service(f"/mavros/param/{name}", timeout=60)
    get = rospy.ServiceProxy("/mavros/param/get", ParamGet)
    put = rospy.ServiceProxy("/mavros/param/set", ParamSet)
    rospy.ServiceProxy("/mavros/param/pull", ParamPull)(force_pull=True)

    settings = SETTINGS_1_14 if get(param_id="EKF2_EV_CTRL").success else SETTINGS_OLDER
    settings = dict(settings, EKF2_EV_DELAY=0.0)
    for name, value in settings.items():
        message = ParamValue()
        if isinstance(value, float):
            message.real = value
        else:
            message.integer = value
        ok = put(param_id=name, value=message).success
        (rospy.loginfo if ok else rospy.logerr)("%s = %s: %s", name, value, "set" if ok else "FAILED")


if __name__ == "__main__":
    main()
