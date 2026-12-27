# Kalman Filter Sensor Fusion for Drone and Rover State Estimation

Extended Kalman filters that tell a drone and a ground robot where they are, how
fast they move and which way they point, using low-cost sensors. Planned for two
Holybro drones, developed in simulation, and tested in real time on a RoboMaster S1 rover.

**Tuna Akyürek** · Individual research project · Summer research internship at
**Aalto University**, Espoo, Finland (July to September 2025) · Supervisor: Prof. Simo Särkkä ·
Advisor: Dr. Kundan Kumar

![Robot path, heading and loop closure](results/figures/robot_square_course.png)

*A RoboMaster S1 drives a small square with an iPhone as its sensor unit. Left and
centre: path and heading estimated from the phone's motion sensors. Right: the
estimated path ends about 0.1 m from its start; without the filter's motion
constraints it drifts by about 11 m.*

## Abstract

Autonomous vehicles need a continuous and reliable estimate of their own motion. This
project develops that capability on two platforms. In simulation, a multirotor flies
waypoint missions, first with a controller that relies entirely on the filter's estimate
and then with the PX4 autopilot in the Gazebo simulator. The drone kits that were
ordered never arrived, so the real-time tests moved to a wheeled robot, where a related filter runs
on a Raspberry Pi and a smartphone supplies the sensor data. In each case the filter turns
noisy, drifting sensors into an estimate that is steady enough to navigate with. The
repository contains the filters, the simulations, the recorded data and the scripts that
reproduce the figures and numbers shown here.

## Introduction

No single inexpensive sensor can follow a moving vehicle. Motion sensors react instantly
but drift away from the truth within seconds. Satellite positioning does not drift, but
it is slow and only accurate to a few metres. Sensor fusion combines the strengths of
both: fast sensors carry the estimate forward, and slower ones keep correcting it.

The project was planned around real drones. Ready-made drones from local shops were not an
option: they give no access to raw motion-sensor data, their built-in filters cannot be
replaced, and they do not allow computing on board. While I studied the theory in the first
weeks, I also worked out what hardware the implementation would need, compared the options
within our constraints and proposed an open setup of two Holybro kits, a small QAV250 and a
larger S500 V2. I planned the purchase together with Dr. Kumar and Prof. Särkkä, and the kits
were ordered. Each has a Pixhawk flight controller with its own motion sensors, a satellite
receiver and a telemetry radio, and each was to carry a Raspberry Pi 4 with a camera. A
smartphone was not part of the plan.

The two kits never arrived. The theory and the simulations were already well
advanced, so we agreed that I would continue on a platform that could be deployed quickly: a
DJI RoboMaster S1 rover with a Raspberry Pi. The S1 is a closed system, and its internal
sensor data could not be read out directly. I therefore mounted a phone on it, which supplies
the motion and position data and sends them to the Raspberry Pi over Wi-Fi.

The work moved forward on two tracks:

* **In the air, in simulation.** Several filters fly the same mission and are compared
  against a known truth. The most capable one also runs beside a complete autopilot stack,
  as it would on a real drone.
* **On the ground, on real hardware.** The rover, the Raspberry Pi and the phone form a
  complete real-time system, tested in repeated drives.

Both tracks share one design, so the ground robot serves as a test bench for the methods
intended for flight. The filter has not been flown on a real drone;
[docs/next_steps.md](docs/next_steps.md) sets out how to get there.

## Approach

This is an individual, self-directed project. I planned it, chose the methods and developed it
from the fundamentals upwards:

1. **Survey and theory.** I started from Bayesian filtering, working through Särkkä and
   Svensson's textbook and its exercises, and from the literature on inertial navigation.
2. **Models.** I derived the motion and measurement models of both vehicles and collected them
   in a common notation.
3. **Drone platform.** I surveyed flight controllers, airframes and components for access to
   raw sensor data, and proposed the QAV250 and S500 V2 kits. The purchase was planned
   together with Dr. Kumar and Prof. Särkkä.
4. **Simulation.** I built the drone and rover simulations to compare filters where the truth
   is known.
5. **Real-time tests.** When the kits did not arrive, I adapted the filter to the RoboMaster S1 and
   built the link between phone, Raspberry Pi and filter.
6. **Analysis.** I recorded raw sensor data in every run, so that each result can be traced,
   questioned and improved.

Prof. Simo Särkkä supervised the internship and Dr. Kundan Kumar advised me during it.

## Results at a glance

| Platform | What was tested | Result |
|---|---|---|
| Drone, simulation | Position error over 10 missions of 4 minutes | **0.33 m**, against 1.95 m for raw GNSS |
| Drone, simulation | Extended against unscented filter | Same accuracy at about **one sixth** of the computing time |
| Drone, simulation | Uncalibrated IMU, tilt error | **0.37°** with bias estimation, 1.71° without |
| Drone, PX4 and Gazebo | Position error, median of 16 flights | **0.08 m**, against 0.32 m for the last GNSS fix |
| Rover, simulation | Position error over 10 drives, all sensors fused | **0.19 m**, against 2.82 m for raw GNSS |
| Robot, real data | Loop closure over 8 square drives | median **0.11 m**, against 11 m from the IMU alone |
| Robot, real data | Turn angle over 26 corners of 90° | **87.8° ± 1.3°** |
| Robot, on the Raspberry Pi 4 | Filter rate over 16 live runs | **47 to 48 updates per second** |

Position errors are root-mean-square values. The robot had no external reference system,
so loop closure and corner angles take the place of a true position error, on the assumption
that it drove a closed square. The update rate was measured live on the robot. The live
version was fast enough but not yet accurate; the accuracy results come from replaying its raw
recordings with the refined filter in this repository. The PX4 results are also replays of
recorded sensor data.

## Drone simulation

The simulated drone climbs to 30 m around a 100 m square. Its controller never sees the
true state, so the flight itself depends on the filter.

![Simulated drone mission](results/figures/drone_mission.png)

*Flown path and altitude, with the noisy GNSS fixes in grey. The remaining error lies
inside the bound that the filter predicts for itself 99.9% of the time.*

Four filters process the same data: an extended Kalman filter with 9 states, the same
filter with 6 additional sensor-bias states, an error-state variant, and an unscented
filter.

![Comparison of the drone filters](results/figures/drone_filter_comparison.png)

*Ten missions per filter; the black bar is the mean. With a calibrated IMU all four filters
are equally accurate. With an uncalibrated one, estimating the sensor biases halves the
position error and reduces the tilt error from 1.7° to 0.4°.*

The result is practical: the extended filter needs about one sixth of the computing time of
the unscented one and gives up nothing here, while bias estimation is what makes it robust
to low-cost sensors.

## PX4 and Gazebo

The error-state filter also runs as a ROS node beside the PX4 autopilot, which flies a
quadrotor through wind in the Gazebo simulator. The node receives the same data streams
that a real flight controller would provide: motion sensors at about 50 Hz and a satellite
fix only three times per second.

![Error-state filter on PX4 flights in Gazebo](results/figures/px4_flights.png)

*Between two fixes the drone moves on, so the last known position can be off by more than a
metre. The filter bridges these gaps. Its settings were chosen on five other flights; the
results come from replaying the recorded sensor data.*

## Ground robot

The rover filter tracks position, heading, velocity and sensor biases. Beyond its
sensors, it uses knowledge of how a wheeled robot moves: wheels do not slide sideways, and
a robot at rest has zero velocity.

![Contribution of each aiding source](results/figures/rover_ablation.png)

*Simulated rover. Knowledge of how the robot moves almost halves the position error without
any additional sensor. The heading sensor mainly improves the heading, from 5.8° to 0.5°.*

On the real robot these constraints are decisive. The test square had legs of only a
few decimetres, while the phone reported a GNSS accuracy of 5 to 22 m, so satellite positioning
could not contribute. The path at the top of this page comes from the motion
sensors and the constraints alone.

## System

```mermaid
flowchart LR
    P["iPhone<br/>replaces the closed robot's sensors:<br/>motion sensors, GNSS"] -- "Wi-Fi, about 48 Hz" --> R["Raspberry Pi 4<br/>receive and calibrate"]
    R --> E["Extended Kalman filter<br/>predict, constrain, correct"]
    E --> L["Position, heading, velocity<br/>live output and logs"]
    P -. "mounted on" .- S["RoboMaster S1"]
```

## Technical summary

| | Drone | Ground robot |
|---|---|---|
| States | Position, velocity, attitude (9), plus accelerometer and gyro biases (15) | Planar position, heading, velocity, 3 biases (8) |
| Filters | EKF, error-state KF, unscented KF | EKF |
| Prediction | IMU at 200 Hz, 50 Hz with PX4 | IMU at 100 Hz in simulation, 48 Hz on the robot |
| Corrections | GNSS 10 Hz, barometer 20 Hz, magnetometer 20 Hz; with PX4: GNSS 3 Hz | GNSS, heading, wheel speed; motion constraints |
| Frame | North-east-down; east-north-up with PX4 | Local plane |
| Covariance update | Joseph form | Joseph form |

The derivations, sensor models, full result tables and limitations are in the
[technical report](docs/technical_report.pdf).

## Repository structure

```
simulation/   drone and rover simulations with all filters (MATLAB / GNU Octave)
              px4_gazebo/  error-state filter with PX4, Gazebo and ROS Noetic (Python)
robot/        real-time and replay software for the Raspberry Pi (Python)
data/         16 robot runs with raw phone data; 21 PX4 flights with true state
results/      evaluation scripts, result tables and figures
docs/         technical report, robot setup guide, plan for continuing the work
```

## Getting started

Reproduce the results from the recorded robot runs and PX4 flights:

```bash
git clone https://github.com/tunaakyurek/ekf-sensor-fusion-drone-rover.git
cd ekf-sensor-fusion-drone-rover
pip install -r robot/requirements.txt

python -m pytest
python robot/replay.py data/robot/raw/20250916_113759.csv
python results/evaluate_robot.py
python results/evaluate_px4_flights.py
python results/make_figures.py
```

Run the simulations in MATLAB or GNU Octave; no toolboxes are needed:

```matlab
addpath simulation/drone simulation/rover
run_monte_carlo('nominal', 1)     % one drone mission, a few minutes
run_rover_ablation(1:10)          % ten rover drives
```

Details: [simulation](simulation/README.md), [PX4 and Gazebo](simulation/px4_gazebo/README.md),
[robot](robot/README.md), [robot data](data/robot/README.md),
[flight data](data/px4_gazebo/README.md) and [results](results/README.md). To rebuild the
robot system, see [docs/robot_setup.md](docs/robot_setup.md).

## Internship

This project comes from a summer research internship that I did in person at the **Department of
Electrical Engineering and Automation (EEA), School of Electrical Engineering, Aalto
University**, in Espoo, Finland. The internship ran
from **21 July to 20 September 2025** (45 working days) under the **Erasmus+** student
mobility programme. At the time I was an undergraduate student at Boğaziçi University,
Istanbul.

| | |
|---|---|
| Supervisor | Prof. Simo Särkkä |
| Advisor | Dr. Kundan Kumar |
| Title | Summer Research Internship on Sensor Fusion and Autonomous Systems |

## Acknowledgements

I thank Prof. Simo Särkkä for his supervision and Dr. Kundan Kumar for his advice during the
internship. I also thank the Department of Electrical Engineering and Automation at Aalto
University for the equipment and working environment, and the Erasmus+ programme for
supporting the stay.

## Licence

This project was developed for academic and research purposes. See
[LICENSE.md](LICENSE.md) for the terms of use and [CITATION.cff](CITATION.cff) for how to
cite it. Third-party components keep their own licences.

## References

1. Särkkä, S., & Svensson, L. (2023). *Bayesian Filtering and Smoothing* (2nd ed.). Cambridge University Press.
2. Thrun, S., Burgard, W., & Fox, D. (2005). *Probabilistic Robotics*. MIT Press.
3. Bar-Shalom, Y., Li, X. R., & Kirubarajan, T. (2001). *Estimation with Applications to Tracking and Navigation: Theory, Algorithms and Software*. John Wiley & Sons.
4. Grewal, M. S., & Andrews, A. P. (2014). *Kalman Filtering: Theory and Practice with MATLAB*. John Wiley & Sons.
5. Julier, S. J., & Uhlmann, J. K. (2004). Unscented filtering and nonlinear estimation. *Proceedings of the IEEE*, 92(3), 401–422.
6. Wan, E. A., & Van Der Merwe, R. (2000). The unscented Kalman filter for nonlinear estimation. *Proceedings of the IEEE 2000 Adaptive Systems for Signal Processing, Communications, and Control Symposium*, 153–158.
7. Crassidis, J. L., & Junkins, J. L. (2011). *Optimal Estimation of Dynamic Systems*. CRC Press.
8. Brown, R. G., & Hwang, P. Y. (2012). *Introduction to Random Signals and Applied Kalman Filtering*. John Wiley & Sons.
9. Simon, D. (2006). *Optimal State Estimation: Kalman, H Infinity, and Nonlinear Approaches*. John Wiley & Sons.
10. Ristic, B., Arulampalam, S., & Gordon, N. (2003). *Beyond the Kalman Filter: Particle Filters for Tracking Applications*. Artech House.
11. Gustafsson, F., Gunnarsson, F., Bergman, N., Forssell, U., Jansson, J., Karlsson, R., & Nordlund, P. J. (2002). Particle filters for positioning, navigation, and tracking. *IEEE Transactions on Signal Processing*, 50(2), 425–437.
12. Foxlin, E. (2005). Pedestrian tracking with shoe-mounted inertial sensors. *IEEE Computer Graphics and Applications*, 25(6), 38–46.
13. Jirawimut, R., Ptasinski, P., Garaj, V., Cecelja, F., & Balachandran, W. (2003). A method for dead reckoning parameter correction in pedestrian navigation system. *IEEE Transactions on Instrumentation and Measurement*, 52(1), 209–215.
14. Shin, S. H., Park, C. G., Kim, J. W., Hong, H. S., & Lee, J. M. (2007). Adaptive step length estimation algorithm using low-cost MEMS inertial sensors. *IEEE Sensors Applications Symposium*.
15. Borenstein, J., & Feng, L. (1996). Measurement and correction of systematic odometry errors in mobile robots. *IEEE Transactions on Robotics and Automation*, 12(6), 869–880.
16. Mahony, R., Hamel, T., & Pflimlin, J. M. (2008). Nonlinear complementary filters on the special orthogonal group. *IEEE Transactions on Automatic Control*, 53(5), 1203–1218.
17. Madyastha, V., Ravindra, V., Mallikarjunan, S., & Goyal, A. (2011). Extended Kalman filter vs. error state Kalman filter for aircraft attitude estimation. *AIAA Guidance, Navigation, and Control Conference*, 6615.
18. Li, M., & Mourikis, A. I. (2013). High-precision, consistent EKF-based visual-inertial odometry. *The International Journal of Robotics Research*, 32(6), 690–711.
19. Bloesch, M., Omari, S., Hutter, M., & Siegwart, R. (2015). Robust visual inertial odometry using a direct EKF-based approach. *2015 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 298–304.
20. Geneva, P., Eckenhoff, K., Lee, W., Yang, Y., & Huang, G. (2020). OpenVINS: A research platform for visual-inertial estimation. *2020 IEEE International Conference on Robotics and Automation (ICRA)*, 4666–4672.
21. Meier, L., Honegger, D., & Pollefeys, M. (2015). PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms. *2015 IEEE International Conference on Robotics and Automation (ICRA)*, 6235–6240.
22. Koubaa, A. (Ed.). (2017). *Robot Operating System (ROS): The Complete Reference (Volume 2)*. Springer.
23. Leutenegger, S., Lynen, S., Bosse, M., Siegwart, R., & Furgale, P. (2015). Keyframe-based visual–inertial odometry using nonlinear optimization. *The International Journal of Robotics Research*, 34(3), 314–334.
24. Qin, T., Li, P., & Shen, S. (2018). VINS-Mono: A robust and versatile monocular visual-inertial state estimator. *IEEE Transactions on Robotics*, 34(4), 1004–1020.
25. Groves, P. D. (2013). *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems* (2nd ed.). Artech House.
26. Solà, J. (2017). Quaternion kinematics for the error-state Kalman filter. *arXiv:1711.02508*.
