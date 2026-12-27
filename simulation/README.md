# Simulation

Three environments with known ground truth, used to develop and compare the filters.

* `drone/` and `rover/` run in MATLAB and in GNU Octave and need no toolboxes.
* [`px4_gazebo/`](px4_gazebo/README.md) runs the error-state filter with PX4, Gazebo and ROS.

## Drone (`drone/`)

A 12-state rigid-body multirotor flies a 3-D waypoint mission. A cascaded
controller closes the loop on the filter estimate and the gyro only, never on the
truth.

| File | Purpose |
|---|---|
| `run_monte_carlo.m` | Repeats the mission over several seeds and writes a CSV file |
| `export_mission.m` | Stores the time history of one mission |
| `simulate_mission.m` | One mission, with any set of filters side by side |
| `drone_parameters.m` | Airframe, sensors and filter tuning (QAV250 and S500 V2, the two drones ordered for the project) |
| `waypoint_controller.m` | Position, velocity and attitude control |
| `models/` | Rigid-body dynamics, strapdown mechanisation, sensors |
| `filters/` | EKF (9 or 15 states), error-state KF (15), unscented KF (9) |

```matlab
cd simulation/drone
run_monte_carlo('nominal', 1:10)       % calibrated IMU, four filters
run_monte_carlo('biased_imu', 1:10)    % uncalibrated IMU, bias-aware filters
```

Coordinates are north-east-down. Rates: IMU 200 Hz, GNSS 10 Hz, barometer and
magnetometer 20 Hz.

## Rover (`rover/`)

A planar robot drives laps of a square with pauses, as in the robot tests. The
eight-state filter has the same equations as `robot/rover_fusion/rover_ekf.py`.

| File | Purpose |
|---|---|
| `run_rover_ablation.m` | Measures what each aiding source contributes |
| `simulate_rover.m` | One run, with several filter configurations side by side |
| `rover_parameters.m`, `rover_path.m` | Sensor values, tuning and course |
| `rover_ekf_predict.m`, `rover_ekf_update.m` | The filter |

```matlab
cd simulation/rover
run_rover_ablation(1:10)
```

## Rules all filters follow

* Only the IMU advances time. A measurement update never predicts, however many
  sensors arrive at once.
* Covariance updates use the Joseph form, and angles are wrapped after each update.
* Every run takes a random seed, so each number can be reproduced.
