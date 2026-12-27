# Recorded PX4 flights

Twenty-one simulated flights of an Iris quadrotor in Gazebo Classic with PX4 and MAVROS.
`flights.csv` lists them. Every flight has three files:

| File | Columns | Source |
|---|---|---|
| `<flight>_imu.csv` | `time`; specific force `ax, ay, az` (m/s²); body rates `gx, gy, gz` (rad/s) | `/mavros/imu/data`, about 50 Hz |
| `<flight>_gnss.csv` | `time`; position `x, y, z` (m) relative to the first fix | `/mavros/global_position/raw/fix`, about 3 Hz |
| `<flight>_truth.csv` | `time`; position (m); velocity (m/s); attitude quaternion | Gazebo, reduced to 50 Hz |

Frames are east-north-up for the world and forward-left-up for the body. Time is in
seconds from the start of the recording. Flights 1 to 5 have no true attitude.

## Columns of `flights.csv`

* `autopilot_source`: `observer` when PX4 navigated on its own estimate, `external` when
  it navigated on the error-state filter of that time. The external flights contain strong
  manoeuvres, because that filter was still being developed.
* `use`: flights 1 to 5 served to choose the noise settings. The other 16 are used for
  evaluation only.
* `roll0_deg`, `pitch0_deg`, `yaw0_deg`: attitude reported by PX4 at the start, used once to
  initialise the filter.

The estimates computed on board during these flights are not included. They come from
earlier filter versions with a different tuning, some of which diverged. The
published results come from replaying the raw sensor data with the current filter.
