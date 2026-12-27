#!/usr/bin/env python3
"""Evaluate the recorded robot runs and write robot_runs.csv.

Every raw log is replayed twice through the pipeline in ``robot/``: once with
the full filter and once with the IMU alone, without motion constraints.
There was no motion-capture system, so three checks replace ground truth:

* standstill  how far position and heading wander while the robot is at rest;
* corners     measured turn angle against the 90 degrees of a square course;
* closure     distance between the start and the end of a closed square.
"""

import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "robot"))

from rover_fusion.phone_stream import read_log                   # noqa: E402
from rover_fusion.pipeline import PipelineConfig, RoverPipeline  # noqa: E402

RAW = ROOT / "data" / "robot" / "raw"


class ImuOnly(RoverPipeline):
    """Same calibration and prediction, but no constraint updates."""

    def _apply_constraints(self, yaw_rate):
        pass


def run(name, pipeline, end):
    times, states = [], []
    for sample in read_log(RAW / f"{name}.csv"):
        if end and sample.timestamp > end:
            break
        x = pipeline.process(sample)
        if x is not None:
            times.append(sample.timestamp)
            states.append(x)
    return np.array(times), np.array(states)


def corner_angles(t, x, rate=0.3, gap=0.35, pad=10):
    """Heading change of every completed turn between 70 and 110 degrees."""
    keep = np.concatenate([[True], np.diff(t) > 0])
    t, heading = t[keep], np.unwrap(x[keep, 2])
    fast = np.flatnonzero(np.abs(np.gradient(heading, t)) > rate)
    if len(fast) == 0:
        return []
    groups = np.split(fast, np.flatnonzero(np.diff(t[fast]) > gap) + 1)
    turns = [heading[min(g[-1] + pad, len(t) - 1)] - heading[max(g[0] - pad, 0)] for g in groups]
    return [a for a in np.degrees(np.abs(turns)) if 70 < a < 110]


def offset(x):
    return float(np.hypot(x[-1, 0], x[-1, 1]))


def main():
    with open(ROOT / "data" / "robot" / "runs.csv", newline="") as handle:
        runs = list(csv.DictReader(handle))
    rows, corners = [], []
    for r in runs:
        name = r["run"]
        end = float(r["use_until_s"]) if r["use_until_s"] else None
        t, x = run(name, RoverPipeline(), end)
        _, free = run(name, ImuOnly(), end)
        _, relaxed = run(name, RoverPipeline(PipelineConfig(turns_on_the_spot=False)), end)
        turns = corner_angles(t, x) if r["course"] != "standstill" else []
        if r["course"] == "square":
            corners += turns
        rows.append({
            "run": name, "course": r["course"], "duration_s": f"{t[-1] - t[0]:.1f}",
            "corners": len(turns), "mean_corner_deg": f"{np.mean(turns):.1f}" if turns else "",
            "end_offset_m": f"{offset(x):.3f}" if r["course"] != "laps" else "",
            "end_offset_without_turn_rule_m": f"{offset(relaxed):.3f}" if r["course"] == "square" else "",
            "end_offset_imu_only_m": f"{offset(free):.2f}" if r["course"] != "laps" else "",
            "heading_change_deg": f"{np.degrees(x[-1, 2]):.2f}" if r["course"] == "standstill" else "",
        })
    with open(Path(__file__).with_name("robot_runs.csv"), "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    square = [r for r in rows if r["course"] == "square"]
    ours = np.array([float(r["end_offset_m"]) for r in square])
    free = np.array([float(r["end_offset_imu_only_m"]) for r in square])
    still = [r for r in rows if r["course"] == "standstill"]
    print(f"Square runs: {len(square)}, closure {ours.min():.2f} to {ours.max():.2f} m, "
          f"median {np.median(ours):.2f} m (IMU only: {free.min():.1f} to {free.max():.1f} m, "
          f"median {np.median(free):.1f} m)")
    print(f"Corners: {len(corners)}, mean {np.mean(corners):.1f} deg, standard deviation {np.std(corners):.1f} deg")
    print(f"Standstill runs: {len(still)}, largest heading change "
          f"{max(abs(float(r['heading_change_deg'])) for r in still):.2f} deg, largest offset "
          f"{1000 * max(float(r['end_offset_m']) for r in still):.0f} mm")


if __name__ == "__main__":
    main()
