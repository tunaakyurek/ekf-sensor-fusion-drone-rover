# Continuing this work

The internship was planned around two Holybro multirotors, a QAV250 and an S500 V2,
which expose their raw sensor data. The ordered kits never arrived, so the aerial
filter was developed in simulation and the real-time work moved to a RoboMaster S1 rover, with a phone in
place of the robot's closed sensors. No phone is needed on a drone. The steps below take
up the drone path where it stopped.

## 1. Obtain the drone hardware

The flight controller must stream raw IMU, GNSS, magnetometer and barometer data
to a companion computer; closed consumer drones do not. The setup ordered during the
internship meets this requirement and remains the recommended starting point:

| | QAV250 Basic Kit | S500 V2 Development Kit |
|---|---|---|
| Flight controller | Pixhawk 6C mini | Pixhawk 6C |
| Power module | PM06 V2 | PM02 V3 |
| Motors and ESCs | 2207 KV1950, 20 A | 2216 KV920, 20 A |
| GNSS and telemetry | M10 module, 433 MHz radio | M10 module, 433 MHz radio |
| Battery (separate) | 4S, 2500 mAh | 4S, 4000 mAh |
| Companion computer (separate) | Raspberry Pi 4 with Camera Module 2 | Raspberry Pi 4 with Camera Module 2 |

A radio transmitter with receiver and a 4S charger are also needed. The QAV250 suits
short indoor tests, the S500 longer flights with more payload. `simulation/drone`
contains mass and inertia values for both frames.

## 2. Fly the current filter in the loop

`simulation/px4_gazebo` already provides the sensor bridge, the filter node, a mission and
a recorder. The filter was retuned after the recorded flights, so the first step is to fly
it again in Gazebo: as an observer, then with `drive_autopilot:=true`. After that, add the
barometer and the GNSS velocity, whose updates exist in the filter but are not connected in
the node.

## 3. Move to the flight computer

Run the node on the Raspberry Pi against the real flight controller. The interface stays
the same: `/mavros/imu/data` for prediction and `/mavros/global_position/raw/fix` for
correction. Raise the IMU stream rate above the 50 Hz of the recordings, measure the delay of
the real GNSS receiver, and set the noise values from static logs. If Python becomes the limit,
port `error_state_filter.py` to C++; it has no dependency apart from linear algebra.

## 4. Test in stages

1. Bench: static logs, then slow rotations by hand.
2. Propellers off: motors running, to measure vibration.
3. Tethered hover, then the waypoint pattern used in simulation.
4. Free flight, with a fallback to the autopilot's own estimate.

Log raw sensors, states, innovations and covariances at full rate, so that every
flight can be replayed.

## Improvements for the ground robot

* **Ground truth.** Motion capture or surveyed markers would turn loop closure into
  a true position error.
* **Magnetometer calibration.** Hard-iron and soft-iron correction on the robot
  would allow an absolute heading.
* **Longer outdoor courses.** GNSS becomes informative once the course is large
  compared with its accuracy.
* **Smoothing.** A Rauch-Tung-Striebel pass would improve recorded trajectories.
* **Visual-inertial odometry.** The phone camera would add observability at low
  speed.
