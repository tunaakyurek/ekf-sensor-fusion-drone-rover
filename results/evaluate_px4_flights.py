#!/usr/bin/env python3
"""Replay the recorded PX4 flights through the error-state filter, write px4_flights.csv.

Each flight holds the raw IMU and GNSS streams and Gazebo's true state. The filter
runs on the raw streams alone; the truth is used only for scoring, from 5 s after
take-off. The last GNSS fix, held until the next one, serves as the reference that
any useful filter must beat.
"""

import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "simulation" / "px4_gazebo" / "px4_gazebo_sim" / "src"))

from px4_gazebo_sim import so3                                   # noqa: E402
from px4_gazebo_sim.error_state_filter import ErrorStateFilter   # noqa: E402

DATA = ROOT / "data" / "px4_gazebo"
SKIP = 5.0          # s
MAX_STEP = 0.1      # s, as in the ROS node


def load(flight, stream):
    return np.genfromtxt(DATA / f"{flight}_{stream}.csv", delimiter=",", names=True)


def columns(table, names):
    return np.column_stack([table[n] for n in names])


def replay(flight, attitude_deg, noise=None):
    """Return time, position, velocity, quaternion and position sigma after every IMU sample."""
    imu, gnss = load(flight, "imu"), load(flight, "gnss")
    accel, gyro = columns(imu, ["ax", "ay", "az"]), columns(imu, ["gx", "gy", "gz"])
    fixes = columns(gnss, ["x", "y", "z"])
    f = ErrorStateFilter(fixes[0], np.zeros(3), so3.from_euler(*np.radians(attitude_deg)), noise)
    rows, nxt = [], 1
    for k in range(1, len(imu)):
        f.predict(accel[k], gyro[k], min(imu["time"][k] - imu["time"][k - 1], MAX_STEP))
        while nxt < len(gnss) and gnss["time"][nxt] <= imu["time"][k]:
            f.update_position(fixes[nxt])
            nxt += 1
        rows.append(np.concatenate([[imu["time"][k]], f.p, f.v, f.q, f.sigma[:3]]))
    return np.array(rows)


def score(flight, est):
    truth, gnss = load(flight, "truth"), load(flight, "gnss")
    est = est[(est[:, 0] >= SKIP) & (est[:, 0] <= truth["time"][-1])]
    t = est[:, 0]

    def true(names):
        return np.column_stack([np.interp(t, truth["time"], truth[n]) for n in names])

    position = true(["x", "y", "z"])
    error = est[:, 1:4] - position
    last = np.searchsorted(gnss["time"], t, side="right") - 1
    held = columns(gnss, ["x", "y", "z"])[last] - position
    velocity = est[:, 4:7] - true(["vx", "vy", "vz"])

    def rmse(e):
        return np.sqrt(np.mean(np.sum(e**2, axis=1)))

    result = {"position_rmse_m": f"{rmse(error):.3f}", "held_gnss_rmse_m": f"{rmse(held):.3f}",
              "largest_error_m": f"{np.linalg.norm(error, axis=1).max():.2f}",
              "velocity_rmse_mps": f"{rmse(velocity):.3f}",
              "inside_3sigma_pct": f"{100 * np.mean(np.abs(error) <= 3 * est[:, 11:14]):.1f}",
              "tilt_rmse_deg": "", "yaw_rmse_deg": ""}
    if "qw" in truth.dtype.names:
        q = columns(truth, ["qw", "qx", "qy", "qz"])
        nearest = np.clip(np.searchsorted(truth["time"], t), 0, len(q) - 1)
        e = np.degrees([so3.log(so3.multiply(so3.conjugate(q[i]), x)) for i, x in zip(nearest, est[:, 7:11])])
        result["tilt_rmse_deg"] = f"{rmse(e[:, :2]):.2f}"
        result["yaw_rmse_deg"] = f"{rmse(e[:, 2:]):.2f}"
    return result


def main():
    with open(DATA / "flights.csv", newline="") as handle:
        flights = list(csv.DictReader(handle))
    rows = []
    for f in flights:
        attitude = [float(f[k]) for k in ("roll0_deg", "pitch0_deg", "yaw0_deg")]
        rows.append({"flight": f["flight"], "use": f["use"], "autopilot_source": f["autopilot_source"],
                     **score(f["flight"], replay(f["flight"], attitude))})
    with open(Path(__file__).with_name("px4_flights.csv"), "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    for use in ("tuning", "evaluation"):
        chosen = [r for r in rows if r["use"] == use]
        print(f"{use}: {len(chosen)} flights")
        for key in ("position_rmse_m", "held_gnss_rmse_m", "velocity_rmse_mps", "tilt_rmse_deg", "yaw_rmse_deg"):
            v = np.array([float(r[key]) for r in chosen if r[key]])
            if len(v):
                print(f"  {key:20s} median {np.median(v):.3f}, range {v.min():.3f} to {v.max():.3f}")


if __name__ == "__main__":
    main()
