# Recorded robot runs

Sixteen runs of an iPhone on a RoboMaster S1, recorded on the Aalto University
campus in Otaniemi, Espoo, between 4 and 16 September 2025. `runs.csv` lists them.

| Folder | Content |
|---|---|
| `raw/` | Phone samples as they arrived on the Raspberry Pi, about 48 per second |
| `live_estimates/` | Output of the filter version that ran on the robot that day |

The live files show that the filter kept up with the sensor stream, at 47 to 48 updates per
second. Their estimates are not accurate: that version ended most runs one to five metres
away from the start, and in several standstill runs its heading turned by about 120°. The
raw recordings were used to find the causes and to refine the calibration, the rest detector
and the constraints. All results in this repository come from replaying `raw/` with the
refined code in `robot/`.

## Columns of `raw/`

| Column | Unit | Note |
|---|---|---|
| `timestamp` | s | phone clock, seconds since reboot |
| `accel_x`, `accel_y`, `accel_z` | m/s² | device frame. Core Motion convention: gravity is included and points down |
| `gyro_x`, `gyro_y`, `gyro_z` | rad/s | device frame |
| `mag_x`, `mag_y`, `mag_z` | µT | uncalibrated; 140 to 260 µT on the robot, several times the Earth's field |
| `gps_lat`, `gps_lon`, `gps_alt` | deg, m | WGS 84 |
| `gps_accuracy` | m | horizontal accuracy reported by the phone |
| `gps_speed`, `gps_course` | m/s, deg | −1 when not available |
| `pressure`, `altitude` | kPa, m | altitude is relative |
| `roll`, `pitch`, `yaw` | rad | phone attitude from Core Motion, for reference |

## Columns of `runs.csv`

`course` is `standstill`, `laps` (repeated turns) or `square` (one lap of
a small square). `use_until_s` trims two runs before the phone was picked up.
`live_rate_hz` is the update rate that the filter reached on the Raspberry Pi.
