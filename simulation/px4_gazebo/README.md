# PX4 and Gazebo

The error-state filter as a ROS node next to a real autopilot stack. PX4 flies an Iris
quadrotor in Gazebo, MAVROS exposes its raw sensor streams, and the node estimates
position, velocity, attitude and IMU biases from the IMU and the GNSS receiver.

```mermaid
flowchart LR
    G["Gazebo<br/>vehicle, wind, sensors"] <--> X["PX4 SITL"]
    X <--> M["MAVROS"]
    M -- "IMU 50 Hz<br/>raw GNSS 3 Hz" --> E["eskf_node"]
    E -- "optional: estimate drives the autopilot" --> M
    O["offboard_mission"] -- "setpoints" --> M
    M --> R["flight_recorder"]
    G -- "true state" --> R
```

## Contents of the package `px4_gazebo_sim`

| Path | Purpose |
|---|---|
| `src/px4_gazebo_sim/error_state_filter.py` | 15-state error-state filter, independent of ROS |
| `src/px4_gazebo_sim/so3.py`, `geodesy.py` | Rotations; latitude and longitude to local coordinates |
| `scripts/eskf_node.py` | Runs the filter on the MAVROS topics |
| `scripts/offboard_mission.py` | Takes off, flies a 5 m square at 2 m height, lands |
| `scripts/flight_recorder.py` | Saves IMU, GNSS and true state as CSV files |
| `scripts/use_external_estimate.py` | Makes PX4 navigate on the filter's estimate |
| `launch/eskf_flight.launch` | Starts one complete flight |
| `worlds/` | `windy` (2 m/s mean wind, 5 m/s gust) and `calm` |

## Requirements

Ubuntu 20.04, ROS Noetic with MAVROS, Gazebo Classic 11, and PX4 1.13 or 1.14 built for
software-in-the-loop (`make px4_sitl_default gazebo-classic`). MAVROS also needs its
GeographicLib data sets (`install_geographiclib_datasets.sh`).

## Fly

```bash
mkdir -p ~/catkin_ws/src
ln -s "$PWD/px4_gazebo_sim" ~/catkin_ws/src/
(cd ~/catkin_ws && catkin_make)

./run_flight.sh                          # the filter listens while PX4 uses its own estimate
./run_flight.sh drive_autopilot:=true    # PX4 flies on the filter's estimate
```

Each flight is saved to `~/px4_flights` in the format of
[data/px4_gazebo](../../data/px4_gazebo/README.md).

## Replay without ROS

```bash
python -m pytest tests
python ../../results/evaluate_px4_flights.py
```

## Design notes

* **Raw GNSS only.** The node uses `global_position/raw/fix`. The topic
  `global_position/local` is the output of PX4's own filter; fusing it would mean
  filtering an estimate that is already filtered.
* **Late fixes.** GNSS fixes arrive about 0.08 s after they were measured. The
  measurement model accounts for this through the velocity.
* **Attitude on the manifold.** The attitude error is a rotation vector in the body
  frame, applied as a quaternion product.
* **No access to the truth.** Only the recorder reads Gazebo's true state.

## Status

The filter was corrected and retuned on the recorded flights, and the published results come
from replaying the recorded sensor data with this version. It has not yet been flown in the
loop.
