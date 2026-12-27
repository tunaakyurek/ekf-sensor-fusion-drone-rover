#!/usr/bin/env python3
"""Draw the figures of the README and the report from the files in this repository.

    python evaluate_robot.py          # writes robot_runs.csv
    python evaluate_px4_flights.py    # writes px4_flights.csv
    python make_figures.py            # writes figures/*.png

The simulation CSV files come from run_monte_carlo.m and run_rover_ablation.m.
"""

import csv
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt                                  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "robot"))

import evaluate_px4_flights as px4                               # noqa: E402
from evaluate_robot import run                                   # noqa: E402
from rover_fusion.pipeline import RoverPipeline                  # noqa: E402

BLUE, ORANGE, GREY, DARK = "#1F5FA8", "#C8641B", "#8A8A8A", "#222222"

plt.rcParams.update({
    "font.size": 11, "axes.titlesize": 12, "axes.labelsize": 11, "xtick.labelsize": 10,
    "ytick.labelsize": 10, "legend.fontsize": 10, "axes.spines.top": False,
    "axes.spines.right": False, "axes.titlelocation": "left", "legend.frameon": False,
    "savefig.dpi": 200, "figure.constrained_layout.use": True,
})


def table(path):
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def save(fig, name):
    fig.savefig(HERE / "figures" / name)
    plt.close(fig)


def spread(n, width=0.22):
    return np.linspace(-width, width, n) if n > 1 else np.zeros(1)


def robot_squares():
    """Reconstructed course, heading trace and loop closure of the square runs."""
    name = "20250916_113759"
    t, x = run(name, RoverPipeline(), None)
    rows = [r for r in table(HERE / "robot_runs.csv") if r["course"] == "square"]
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(11.5, 3.9), width_ratios=[1, 1.15, 1.05])

    a.plot(x[:, 1], x[:, 0], color=BLUE, lw=2)
    a.plot(0, 0, "o", ms=9, mfc="white", mec=DARK, mew=1.8)
    a.plot(x[-1, 1], x[-1, 0], "s", ms=8, color=ORANGE)
    a.annotate("start", (0, 0), (0.035, 0.015))
    a.annotate("end", (x[-1, 1], x[-1, 0]), (x[-1, 1] + 0.035, x[-1, 0] - 0.075), color="#A04F12")
    a.set(xlabel="right (m)", ylabel="forward (m)", title="Path from the phone IMU")
    a.set_aspect("equal", adjustable="datalim")
    a.margins(0.18)

    heading = np.degrees(np.unwrap(x[:, 2]))
    for k in range(5):
        b.axhline(90 * k, color="#D5D5D5", lw=1, zorder=0)
    b.plot(t - t[0], heading, color=BLUE, lw=2)
    b.set(xlabel="time (s)", ylabel="heading (deg)", yticks=range(0, 361, 90),
          title="Heading over four corners")
    b.margins(0.03)

    ours = np.array([float(r["end_offset_m"]) for r in rows])
    free = np.array([float(r["end_offset_imu_only_m"]) for r in rows])
    for i, (v, colour, marker) in enumerate([(free, GREY, "D"), (ours, BLUE, "o")]):
        c.scatter(i + spread(len(v)), v, s=42, color=colour, marker=marker, zorder=3)
        c.hlines(np.median(v), i - 0.34, i + 0.34, color=DARK, lw=2, zorder=4)
        c.text(i + 0.38, np.median(v), f"{np.median(v):.2g} m", va="center")
    c.set_yscale("log")
    c.set(xticks=[0, 1], xticklabels=["IMU only", "EKF with motion\nconstraints"], xlim=(-0.5, 1.75),
          ylim=(0.01, 40), ylabel="start-to-end distance (m)", title="Loop closure, 8 runs")
    c.set_yticks([0.01, 0.1, 1, 10], ["0.01", "0.1", "1", "10"])
    save(fig, "robot_square_course.png")


def drone_mission():
    """Closed-loop waypoint mission with the filter estimate in the loop."""
    d = np.genfromtxt(HERE / "drone_mission_seed1.csv", delimiter=",", names=True)
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(11.5, 3.9), width_ratios=[1, 1.05, 1.2])
    a.plot(d["gps_y"], d["gps_x"], ".", ms=3, color="#C9C9C9", label="GNSS fixes")
    a.plot(d["true_y"], d["true_x"], color=DARK, lw=3.2, label="truth")
    a.plot(d["est_y"], d["est_x"], color=ORANGE, lw=1.4, ls=(0, (4, 2)), label="EKF")
    a.set(xlabel="east (m)", ylabel="north (m)", title="Flown path, plan view")
    a.set_aspect("equal", adjustable="datalim")
    a.legend(loc="center", handlelength=1.8)

    b.plot(d["time"], -d["gps_z"], ".", ms=2.5, color="#C9C9C9")
    b.plot(d["time"], -d["true_z"], color=DARK, lw=3.2)
    b.plot(d["time"], -d["est_z"], color=ORANGE, lw=1.4, ls=(0, (4, 2)))
    b.set(xlabel="time (s)", ylabel="altitude (m)", title="Altitude")
    b.margins(x=0.02)

    err = d["est_x"] - d["true_x"]
    c.fill_between(d["time"], -3 * d["sigma_x"], 3 * d["sigma_x"], color="#DCE6F2", label="3σ bound")
    c.plot(d["time"], err, color=BLUE, lw=1.3, label="error")
    c.set(xlabel="time (s)", ylabel="position error (m)", ylim=(-2.2, 2.6),
          title="North error and its predicted bound")
    c.legend(loc="upper right", ncols=2)
    c.margins(x=0.02)
    save(fig, "drone_mission.png")


def monte_carlo_panel(ax, rows, metric, order, title, ylabel):
    gps = [float(r["gps_rmse_m"]) for r in rows if r["filter"] == order[0]]
    for i, name in enumerate(order):
        v = np.array([float(r[metric]) for r in rows if r["filter"] == name])
        colour = {"EKF-9": GREY, "UKF-9": GREY, "EKF-15": BLUE, "ESKF-15": ORANGE}[name]
        ax.scatter(i + spread(len(v)), v, s=30, color=colour, zorder=3,
                   marker={"EKF-9": "o", "UKF-9": "D", "EKF-15": "s", "ESKF-15": "^"}[name])
        ax.hlines(v.mean(), i - 0.34, i + 0.34, color=DARK, lw=2, zorder=4)
    ax.set_xticks(range(len(order)), order)
    ax.set(xlim=(-0.6, len(order) - 0.4), ylabel=ylabel, title=title)
    return np.mean(gps)


def drone_filters():
    nominal, biased = table(HERE / "drone_nominal.csv"), table(HERE / "drone_biased_imu.csv")
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(11.5, 3.7), width_ratios=[1.25, 1, 1])
    monte_carlo_panel(a, nominal, "position_rmse_m", ["EKF-9", "UKF-9", "EKF-15", "ESKF-15"],
                      "Calibrated IMU: all filters agree", "position RMSE (m)")
    monte_carlo_panel(b, biased, "position_rmse_m", ["EKF-9", "EKF-15", "ESKF-15"],
                      "Biased IMU: position", "position RMSE (m)")
    monte_carlo_panel(c, biased, "tilt_rmse_deg", ["EKF-9", "EKF-15", "ESKF-15"],
                      "Biased IMU: tilt", "roll-pitch RMSE (deg)")
    for ax in (a, b, c):
        ax.grid(axis="y", color="#E6E6E6", lw=0.8)
        ax.set_axisbelow(True)
    a.set_ylim(0, 1.2)
    b.set_ylim(0, 1.2)
    c.set_ylim(0, 4)
    save(fig, "drone_filter_comparison.png")


def rover_ablation():
    rows = table(HERE / "rover_ablation.csv")
    d = np.genfromtxt(HERE / "rover_course_seed1.csv", delimiter=",", names=True)
    fig, (a, b) = plt.subplots(1, 2, figsize=(11.5, 4.3), width_ratios=[1, 1.75])
    a.plot(d["gps_x"], d["gps_y"], ".", ms=3, color="#C9C9C9", label="GNSS fixes")
    a.plot(d["ekf_x"], d["ekf_y"], color=BLUE, lw=1.2, label="EKF, all aiding")
    a.plot(d["true_x"], d["true_y"], color=DARK, lw=2.0, ls=(0, (1.2, 1.2)), label="truth")
    a.set(xlabel="x (m)", ylabel="y (m)", title="Five laps of a square course")
    a.set_aspect("equal", adjustable="datalim")
    a.legend(loc="upper center", bbox_to_anchor=(0.45, -0.17), ncols=3, handlelength=1.8, columnspacing=1.2)

    names = ["GNSS", "GNSS + heading", "GNSS + heading + constraints",
             "GNSS + heading + constraints + wheel odometry"]
    labels = ["raw GNSS", "EKF: GNSS + IMU", "+ heading", "+ motion constraints", "+ wheel odometry"]
    data = [[float(r["gps_rmse_m"]) for r in rows if r["configuration"] == names[0]]]
    data += [[float(r["position_rmse_m"]) for r in rows if r["configuration"] == n] for n in names]
    y = np.arange(len(labels))[::-1]
    means = [np.mean(v) for v in data]
    b.barh(y, means, color=["#BDBDBD", "#A9C1DE", "#7FA5D0", "#4E82BD", BLUE], height=0.62)
    for yi, v, m in zip(y, data, means):
        b.scatter(v, yi + spread(len(v), 0.18), s=9, color=DARK, zorder=3)
        b.text(max(v) + 0.05, yi, f"{m:.2f} m", va="center")
    b.set_yticks(y, labels)
    b.set(xlabel="position RMSE (m), bar = mean of 10 runs", xlim=(0, 3.3),
          title="Position error as aiding sources are added")
    save(fig, "rover_ablation.png")


def px4_flights():
    """One PX4 flight in Gazebo, its position error, and all evaluation flights."""
    name = "flight_06"
    index = {r["flight"]: r for r in table(ROOT / "data" / "px4_gazebo" / "flights.csv")}
    est = px4.replay(name, [float(index[name][k]) for k in ("roll0_deg", "pitch0_deg", "yaw0_deg")])
    truth, gnss = px4.load(name, "truth"), px4.load(name, "gnss")
    rows = [r for r in table(HERE / "px4_flights.csv") if r["use"] == "evaluation"]
    fig, (a, b, c) = plt.subplots(1, 3, figsize=(11.5, 3.9), width_ratios=[1, 1.35, 1])

    a.plot(gnss["x"], gnss["y"], ".", ms=6, color="#ADADAD", label="GNSS fixes")
    a.plot(truth["x"], truth["y"], color=DARK, lw=3.0, label="truth")
    a.plot(est[:, 1], est[:, 2], color=ORANGE, lw=1.4, ls=(0, (4, 2)), label="ESKF")
    a.set(xlabel="east (m)", ylabel="north (m)", title="Flown path, plan view")
    a.set_aspect("equal", adjustable="datalim")
    a.legend(loc="center", handlelength=1.8)

    use = (est[:, 0] >= px4.SKIP) & (est[:, 0] <= truth["time"][-1])
    t = est[use, 0]
    true = np.column_stack([np.interp(t, truth["time"], truth[k]) for k in "xyz"])
    last = np.searchsorted(gnss["time"], t, side="right") - 1
    held = np.column_stack([gnss[k] for k in "xyz"])[last]
    b.plot(t, np.linalg.norm(held - true, axis=1), color=GREY, lw=1.0, label="last GNSS fix")
    b.plot(t, np.linalg.norm(est[use, 1:4] - true, axis=1), color=BLUE, lw=1.6, label="ESKF")
    b.set(xlabel="time since take-off (s)", ylabel="position error (m)", title="Error during this flight")
    b.set_ylim(0, 1.3 * np.linalg.norm(held - true, axis=1).max())
    b.legend(loc="upper right", ncols=2)
    b.margins(x=0.02)

    for i, (key, colour, marker) in enumerate([("held_gnss_rmse_m", GREY, "D"), ("position_rmse_m", BLUE, "o")]):
        v = np.array([float(r[key]) for r in rows])
        c.scatter(i + spread(len(v), 0.28), v, s=34, color=colour, marker=marker, zorder=3)
        c.hlines(np.median(v), i - 0.36, i + 0.36, color=DARK, lw=2, zorder=4)
        c.text(i + 0.40, np.median(v), f"{np.median(v):.2f} m", va="center")
    c.set(xticks=[0, 1], xticklabels=["last GNSS fix", "ESKF"], xlim=(-0.5, 1.85), ylim=(0, 0.8),
          ylabel="position RMSE (m)", title=f"All {len(rows)} evaluation flights")
    save(fig, "px4_flights.png")


if __name__ == "__main__":
    robot_squares()
    drone_mission()
    drone_filters()
    rover_ablation()
    px4_flights()
