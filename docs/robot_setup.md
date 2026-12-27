# Setting up the robot

## Hardware

| Part | Role |
|---|---|
| iPhone with the SensorLog app | accelerometer, gyroscope, magnetometer, barometer, GNSS |
| Raspberry Pi 4 | receives the stream, runs the filter, stores the logs |
| DJI RoboMaster S1 | mobile platform, driven by its own app |
| Wi-Fi access point | common network for the phone and the Pi |

The phone is needed because the S1 is a closed system: its internal sensor data could not be
read out directly. On an open drone, the flight controller takes this role.

Mount the phone rigidly near the centre of the chassis. Any flat orientation
works, because calibration finds gravity. If the phone is turned relative to the
robot, set `mount_yaw_deg` in `PipelineConfig`; the recorded runs use −90°.

## 1. Prepare the Raspberry Pi

```bash
git clone https://github.com/tunaakyurek/ekf-sensor-fusion-drone-rover.git
cd ekf-sensor-fusion-drone-rover/robot
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest tests
```

## 2. Configure the phone

In SensorLog, select accelerometer, gyroscope, magnetometer, barometer and
location. Set the logging rate to 50 Hz, the format to JSON and the target to the
address of the Pi on UDP port 5555.

## 3. Check the stream

```bash
python check_connection.py --port 5555
```

Expect 45 to 50 samples per second. If nothing arrives, check that both devices
share a network and that a firewall does not block the port.

## 4. Record a run

```bash
python live.py --port 5555 --output logs
```

1. Place the phone on the robot within the first five seconds.
2. Leave the robot still until the program prints `Phase: running`.
3. Drive the course. To repeat the square test, paste `onboard/lab_drive.py` into
   a Python project in the Lab section of the RoboMaster app and call `square()`.
4. Let the robot rest for two seconds at the end, then press Ctrl+C.

## 5. Reprocess it

```bash
python replay.py logs/raw_<date>_<time>.csv --output logs/replay.csv
```

## Tuning

| Symptom | First thing to check |
|---|---|
| Heading drifts at rest | longer standstill at the start; `still_rate` threshold |
| Position overshoots on straight legs | tilt of the phone mount; `q_accel` |
| Filter never starts | vibration above `still_accel_std` |
| Sideways motion in the path | `mount_yaw_deg`; then `lateral_slip` |

## Safety

Test in a clear area at low speed, keep the stop button within reach, and check
the battery before each session.
