# Results

| File | Content | Produced by |
|---|---|---|
| `drone_nominal.csv` | 10 missions, 4 filters, calibrated IMU | `run_monte_carlo('nominal', 1:10)` |
| `drone_biased_imu.csv` | 10 missions, 3 filters, uncalibrated IMU | `run_monte_carlo('biased_imu', 1:10)` |
| `drone_mission_seed1.csv` | Time history of mission 1 on the EKF-9 | `export_mission(1)` |
| `rover_ablation.csv` | 10 drives, 4 sensor configurations | `run_rover_ablation(1:10, 'rover_ablation.csv', 'rover_course_seed1.csv')` |
| `rover_course_seed1.csv` | Path of drive 1 | same call |
| `robot_runs.csv` | 16 recorded robot runs | `python evaluate_robot.py` |
| `px4_flights.csv` | 21 recorded PX4 flights, replayed | `python evaluate_px4_flights.py` |
| `figures/` | Figures of the main README and the report | `python make_figures.py` |

The simulation functions are in `simulation/` and write to the current MATLAB folder
unless given a file name. A drone mission with four filters takes several minutes in GNU
Octave; the random seeds are fixed. Octave and MATLAB draw different random
numbers from the same seed, so results agree statistically rather than digit by digit
between the two. The published files were computed with GNU Octave.

`step_time_ms` is the average computing time of one 5 ms filter step, including any sensor
updates. It depends on the computer; only the ratio between filters is meaningful.

## How the PX4 flights are evaluated

`evaluate_px4_flights.py` feeds the raw IMU and GNSS streams of each flight to the filter
and compares the estimate with Gazebo's true state, from 5 s after take-off to the end. The
reference is the last GNSS fix, held until the next one arrives. The noise settings and
the GNSS delay were chosen on the five flights marked `tuning`; the 16 flights marked
`evaluation` were not used for that.

## How the robot runs are evaluated

There was no motion-capture system. `evaluate_robot.py` uses three checks instead:

* **Standstill:** change of heading and position while the robot rests.
* **Corners:** measured turn angle against the 90° of a square.
* **Loop closure:** distance between the start and the end of a closed square.

Each square run is replayed with the full filter, without the turn-on-the-spot rule, and
with the IMU alone. All three variants share the same calibration.
