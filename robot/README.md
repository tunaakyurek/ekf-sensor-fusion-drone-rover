# Robot: real-time estimation on a RoboMaster S1

An iPhone mounted on a DJI RoboMaster S1 streams its motion sensors over Wi-Fi
to a Raspberry Pi 4. The Pi estimates the robot's position, heading and velocity
with an eight-state extended Kalman filter.

The robot stands in for the two Holybro drones, a QAV250 and an S500 V2, that were ordered for
the project and never arrived. They would have carried their own open sensors. The S1 is a closed system
whose internal sensor data could not be read out directly, so the phone provides them,
together with the wireless link to the Raspberry Pi.

```
iPhone (SensorLog)  --UDP/TCP JSON-->  Raspberry Pi: parse, level, EKF  -->  CSV logs
RoboMaster S1       <-- test drives from the Lab section of the RoboMaster app
```

## Contents

| Path | Purpose |
|---|---|
| `live.py` | Runs the filter on the live phone stream and logs raw samples and estimates |
| `replay.py` | Reprocesses a recorded log with exactly the same code |
| `check_connection.py` | Confirms that samples arrive, and at what rate |
| `rover_fusion/pipeline.py` | Calibration, levelling, motion constraints and the filter loop |
| `rover_fusion/rover_ekf.py` | Eight-state planar EKF |
| `rover_fusion/aerial_ekf.py` | Nine-state EKF for three-dimensional motion |
| `rover_fusion/phone_stream.py` | Network receiver and message parser |
| `rover_fusion/waypoints.py` | Waypoint follower that uses the state estimate |
| `onboard/lab_drive.py` | Test drives that run on the robot itself |
| `tests/` | Unit tests, and replays of recorded runs |

## Quick start

```bash
pip install -r requirements.txt
python -m pytest tests
python replay.py ../data/robot/raw/20250916_113759.csv
```

To run on the robot, follow [docs/robot_setup.md](../docs/robot_setup.md).

## How a run works

1. **Settling.** The first five seconds are ignored while the phone is placed on
   the robot. The pipeline then waits for one second of stillness.
2. **Calibration.** The still samples give the direction of gravity and the gyro
   bias. Gravity levels the IMU, so the phone need not lie perfectly flat.
3. **Running.** Each sample drives the prediction. Motion constraints, and GNSS
   when it is accurate enough, correct the drift.

## Motion constraints

| Constraint | Applied when | Effect |
|---|---|---|
| Non-holonomic (NHC) | the robot drives | wheels do not slide sideways |
| Zero velocity (ZUPT) | the last second was still | stops velocity drift |
| Zero angular rate (ZARU) | the last second was still | re-estimates the gyro bias |
| Turn on the spot | yaw rate above 0.5 rad/s | no translation while turning |

The turn-on-the-spot rule matches the square test course, where the robot stops
before each corner. Set `turns_on_the_spot=False` in `PipelineConfig` for courses
with rolling turns.

## Using GNSS and the magnetometer

`PipelineConfig(use_gnss=True)` adds GNSS position updates, weighted by the
accuracy that the phone reports. It is off by default because the reported
accuracy of the recorded runs (5 to 22 m) is much larger than the course itself.
The filter also accepts heading and GNSS velocity (`update_heading`,
`update_velocity`); a speed-dependent blend of magnetometer heading and GNSS
course suits longer outdoor drives.
