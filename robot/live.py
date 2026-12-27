#!/usr/bin/env python3
"""Run the rover filter live on the Raspberry Pi.

    python live.py --port 5555 --output ../data/robot/new_run

Listens for the phone stream, runs the EKF on every sample and writes two CSV
files: the raw samples (for replay) and the estimates. Stop with Ctrl+C.
"""

import argparse
import csv
import time
from pathlib import Path

import numpy as np

from rover_fusion.phone_stream import listen
from rover_fusion.pipeline import RoverPipeline

RAW_FIELDS = ["timestamp", "accel_x", "accel_y", "accel_z", "gyro_x", "gyro_y", "gyro_z",
              "mag_x", "mag_y", "mag_z", "gps_lat", "gps_lon", "gps_accuracy", "gps_speed",
              "gps_course", "pressure", "altitude"]
STATE_FIELDS = ["timestamp", "x", "y", "theta", "vx", "vy",
                "bias_accel_x", "bias_accel_y", "bias_angular_velocity"]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=5555)
    parser.add_argument("--protocol", choices=["udp", "tcp"], default="udp")
    parser.add_argument("--output", type=Path, default=Path("logs"))
    args = parser.parse_args()

    args.output.mkdir(parents=True, exist_ok=True)
    tag = time.strftime("%Y%m%d_%H%M%S")
    pipeline, phase, count, began = RoverPipeline(), None, 0, None
    print(f"Listening on {args.protocol.upper()} port {args.port}. Place the phone and keep the robot still.")

    with open(args.output / f"raw_{tag}.csv", "w", newline="") as raw_file, \
         open(args.output / f"estimate_{tag}.csv", "w", newline="") as state_file:
        raw, states = csv.writer(raw_file), csv.writer(state_file)
        raw.writerow(RAW_FIELDS)
        states.writerow(STATE_FIELDS)
        try:
            for s in listen(args.port, args.protocol):
                raw.writerow([s.timestamp, *s.accel, *s.gyro, *(s.mag or ("", "", "")), s.latitude,
                              s.longitude, s.gps_accuracy, s.gps_speed, s.gps_course, s.pressure, s.altitude])
                x = pipeline.process(s)
                if pipeline.phase != phase:
                    phase = pipeline.phase
                    print(f"Phase: {phase}")
                if x is None:
                    continue
                states.writerow([s.timestamp, *x])
                began = began or time.monotonic()
                count += 1
                if count % 100 == 0:
                    rate = count / (time.monotonic() - began)
                    print(f"x {x[0]:6.2f} m  y {x[1]:6.2f} m  heading {np.degrees(x[2]):6.1f} deg  {rate:4.1f} Hz")
        except KeyboardInterrupt:
            print(f"\nStopped after {count} filter updates.")


if __name__ == "__main__":
    main()
