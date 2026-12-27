"""Test drives for the RoboMaster S1, run from the Lab section of the RoboMaster app.

Paste this file into a Python project in the app and call one of the functions
at the bottom. The Lab runtime provides robot_ctrl, chassis_ctrl and rm_define;
it accepts only a small part of the standard library, so the script imports only
time and avoids formatted strings.

Keep the area clear and a hand near the stop button.
"""

import time

SPEED = 300            # mm/s
YAW_RATE = 30          # deg/s
PAUSE = 1.0            # s between moves, long enough for zero-velocity updates


def stop():
    chassis_ctrl.set_trans_speed(0)
    chassis_ctrl.set_rotate_speed(0)


def drive(distance_m, speed=SPEED):
    """Drive straight for a distance estimated from speed and time."""
    chassis_ctrl.set_trans_speed(speed if distance_m >= 0 else -speed)
    chassis_ctrl.set_rotate_speed(0)
    time.sleep(abs(distance_m) * 1000.0 / speed)
    stop()


def turn(angle_deg, rate=YAW_RATE):
    """Turn on the spot; a positive angle uses a positive rotation speed."""
    chassis_ctrl.set_trans_speed(0)
    chassis_ctrl.set_rotate_speed(rate if angle_deg >= 0 else -rate)
    time.sleep(abs(angle_deg) / float(rate))
    stop()


def square(side_m=0.5, laps=1):
    """Square course used to check heading and loop closure."""
    robot_ctrl.set_mode(rm_define.robot_mode_chassis_follow)
    try:
        for _ in range(4 * laps):
            drive(side_m)
            time.sleep(PAUSE)
            turn(90)
            time.sleep(PAUSE)
    finally:
        stop()


def out_and_back(distance_m=1.0):
    robot_ctrl.set_mode(rm_define.robot_mode_chassis_follow)
    try:
        drive(distance_m)
        time.sleep(PAUSE)
        turn(180)
        time.sleep(PAUSE)
        drive(distance_m)
    finally:
        stop()


# square(0.5)
# out_and_back(1.0)
