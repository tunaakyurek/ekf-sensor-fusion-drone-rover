#!/usr/bin/env python3
"""Reprocess recorded runs with the same code that runs live on the robot.

    python replay.py ../data/robot/raw/20250916_113759.csv --output /tmp/run.csv
"""

import argparse
import csv
from pathlib import Path

import numpy as np

from rover_fusion.phone_stream import read_log
from rover_fusion.pipeline import PipelineConfig, RoverPipeline


def replay(path, config=None, end=None):
    """Return (time, states, pipeline) for one raw log; ``end`` trims it in seconds."""
    pipeline = RoverPipeline(config or PipelineConfig())
    times, states = [], []
    for sample in read_log(path):
        if end is not None and sample.timestamp > end:
            break
        x = pipeline.process(sample)
        if x is not None:
            times.append(sample.timestamp)
            states.append(x)
    return np.array(times), np.array(states), pipeline


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log", type=Path)
    parser.add_argument("--output", type=Path, help="write the estimated states to this CSV file")
    args = parser.parse_args()

    t, x, _ = replay(args.log)
    if len(t) == 0:
        raise SystemExit("The phone never came to rest in this log, so the filter could not start.")
    print(f"{args.log.name}: {len(t)} updates over {t[-1] - t[0]:.1f} s, "
          f"final position ({x[-1, 0]:.2f}, {x[-1, 1]:.2f}) m, heading {np.degrees(x[-1, 2]):.1f} deg")
    if args.output:
        with open(args.output, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["time", "x", "y", "theta", "vx", "vy",
                             "bias_accel_x", "bias_accel_y", "bias_angular_velocity"])
            writer.writerows([ti, *xi] for ti, xi in zip(t, x))


if __name__ == "__main__":
    main()
