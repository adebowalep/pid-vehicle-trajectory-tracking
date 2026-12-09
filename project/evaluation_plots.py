"""Evaluation figures drawn from archived telemetry only (no CARLA, nothing synthetic).

Called by analyze_runs.py --plots <folder>. Every x axis is simulation time in seconds.
"""
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import analyze_runs as ar

GREY, BLUE, ORANGE, RED, GREEN = "#6b7280", "#2563eb", "#ea580c", "#dc2626", "#16a34a"
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.3,
                     "axes.spines.top": False, "axes.spines.right": False})


def group(r):
    """Colour group of a valid run, by its gains."""
    sk, sp, ski = float(r["steer_kp"]), float(r["speed_kp"]), float(r["speed_ki"])
    if sp >= 0.4:
        return "speed Kp 0.40", ORANGE
    if ski == 0.0:
        return "speed Ki = 0", RED
    if sk == 0.7 and sp == 0.15:
        return "selected (0.70 / 0.15)", BLUE
    if sk == 0.3 and sp == 0.25 and ski == 0.05:
        return "baseline (0.30 / 0.25)", GREY
    return "other single changes", GREEN


def tel(runs_dir, run):
    return ar.read_telemetry(os.path.join(runs_dir, run))


def save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    path = os.path.join(out, name)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("wrote", path)


def comparison_bars(rows, out):
    valid = [r for r in rows if r["valid"] and r["reference_clock"] == "sim"]
    metrics = [("heading_rmse_rad", "heading RMSE [rad]"),
               ("speed_rmse_launch", "speed RMSE after 8 s [m/s]"),
               ("max_overshoot_cruise", "max overshoot above 3 m/s target [m/s]"),
               ("steer_variation_per_s", "steering variation [1/s]")]
    fig, axes = plt.subplots(len(metrics), 1, sharex=True, figsize=(11, 9))
    names = [r["run"] for r in valid]
    for ax, (key, label) in zip(axes, metrics):
        ax.bar(names, [r[key] for r in valid], color=[group(r)[1] for r in valid])
        ax.set_ylabel(label)
    handles = {}
    for r in valid:
        name, colour = group(r)
        handles[name] = plt.Rectangle((0, 0), 1, 1, color=colour)
    axes[0].legend(handles.values(), handles.keys(), ncol=3, fontsize=8, loc="upper right")
    axes[0].set_title("Runs 02-18 (simulation clock; run03 and run12 are invalid and not drawn)")
    plt.setp(axes[-1].get_xticklabels(), rotation=60)
    save(fig, out, "comparison_metrics.png")


def speed_tracking(runs_dir, out):
    picks = [("run02", "baseline (steer 0.30, speed 0.25/0.05)", GREY),
             ("run18", "selected (steer 0.70, speed 0.15/0.05)", BLUE),
             ("run05", "speed Kp 0.40, Ki 0.02 (high-gain overshoot)", ORANGE),
             ("run08", "speed Ki = 0 (no integral)", RED)]
    fig, axes = plt.subplots(2, 2, sharex=True, sharey=True, figsize=(11, 6.5))
    for ax, (run, title, colour) in zip(axes.flat, picks):
        d = tel(runs_dir, run)
        ax.plot(d.sim_time, d.ref_speed, "--", color="black", lw=1, label="reference")
        ax.plot(d.sim_time, d.speed, color=colour, lw=1.6, label="measured")
        ax.set_title("%s: %s" % (run, title), fontsize=9)
        ax.legend(loc="upper right", fontsize=8)
    for ax in axes[1]:
        ax.set_xlabel("simulation time [s]")
    for ax in axes[:, 0]:
        ax.set_ylabel("speed [m/s]")
    save(fig, out, "speed_tracking_comparison.png")


def heading_vs_kp(runs_dir, out):
    picks = [("run02", "Kp 0.3", GREY), ("run06", "Kp 0.5", GREEN), ("run09", "Kp 0.7", BLUE),
             ("run15", "Kp 1.0", ORANGE)]
    fig, (a, b) = plt.subplots(2, 1, sharex=True, figsize=(11, 6.5))
    for run, label, colour in picks:
        d = tel(runs_dir, run)
        a.plot(d.sim_time, d.heading_error, color=colour, lw=1.3, label="steering %s (%s)" % (label, run))
        b.plot(d.sim_time, d.steer, color=colour, lw=1.3)
    a.set_ylabel("heading error [rad]")
    b.set_ylabel("steer command [-1..1]")
    b.set_xlabel("simulation time [s]")
    a.legend(fontsize=8, ncol=2)
    a.set_title("Steering Kp sweep, all other gains equal (speed 0.25/0.05/0, steering Ki 0.002, Kd 0.05)")
    save(fig, out, "steering_kp_sweep.png")


def smoothness_tradeoff(rows, out):
    valid = [r for r in rows if r["valid"] and r["reference_clock"] == "sim"]
    fig, ax = plt.subplots(figsize=(7.5, 5.5))
    for r in valid:
        name, colour = group(r)
        ax.scatter(r["steer_variation_per_s"], r["heading_rmse_rad"], color=colour, s=45)
        ax.annotate(r["run"][3:], (r["steer_variation_per_s"], r["heading_rmse_rad"]),
                    textcoords="offset points", xytext=(4, 3), fontsize=8)
    ax.set_xlabel("steering variation: sum|du| / duration [1/s]  (lower = smoother)")
    ax.set_ylabel("heading RMSE [rad]  (lower = tighter)")
    ax.set_title("Tracking accuracy versus steering activity (numbers = run id)")
    save(fig, out, "tracking_vs_smoothness.png")


def startup(runs_dir, out):
    picks = [("run02", GREY), ("run05", ORANGE), ("run18", BLUE)]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    for run, colour in picks:
        d = tel(runs_dir, run)
        d = d[d.sim_time < 16]
        axes[0].plot(d.sim_time, d.speed, "o-", color=colour, ms=3, lw=1.2, label=run)
        axes[1].plot(d.sim_time, d.throttle, "o-", color=colour, ms=3, lw=1.2)
        gap = np.diff(d.sim_time.to_numpy())
        axes[2].plot(d.sim_time.to_numpy()[1:], gap, "o-", color=colour, ms=3, lw=1.2)
    axes[0].axhline(3.0, color="black", ls="--", lw=1)
    axes[0].set_ylabel("speed [m/s]")
    axes[0].legend()
    axes[0].set_title("Start-up: the speed jump follows a ~1.7 s simulation-time gap, not a gain change")
    axes[1].set_ylabel("throttle")
    axes[2].set_ylabel("time between control samples [s]")
    axes[2].set_xlabel("simulation time [s]")
    save(fig, out, "startup_transient.png")


def control_period(runs_dir, rows, out):
    gaps = []
    for r in rows:
        if r["valid"] and r["reference_clock"] == "sim":
            gaps.extend(np.diff(tel(runs_dir, r["run"]).sim_time.to_numpy()))
    gaps = np.array(gaps)
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.hist(gaps, bins=60, color=BLUE)
    ax.set_yscale("log")
    ax.axvline(1.0, color=RED, ls="--", label="1 s: PID treats it as a gap")
    ax.set_xlabel("time between consecutive control samples [s]")
    ax.set_ylabel("count (log)")
    ax.set_title("Control period, all valid sim-clock runs: median %.2f s (%.1f Hz), %d samples"
                 % (np.median(gaps[gaps > 0]), 1 / np.median(gaps[gaps > 0]), gaps.size))
    ax.legend()
    save(fig, out, "control_period.png")


def bend(runs_dir, out):
    d = tel(runs_dir, "run18")
    d = d[(d.sim_time > 60) & (d.sim_time < 86)]
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    axes[0].plot(d.sim_time, d.desired_heading, color=GREY, label="desired heading")
    axes[0].plot(d.sim_time, d.yaw, color=BLUE, label="actual heading")
    axes[0].set_ylabel("heading [rad]")
    axes[0].legend()
    axes[0].set_title("run18: the ~75 degree bend at x = 225-230 m")
    axes[1].plot(d.sim_time, d.heading_error, color=ORANGE)
    axes[1].axhline(0, color="black", lw=0.6)
    axes[1].set_ylabel("heading error [rad]")
    axes[2].plot(d.sim_time, d.steer, color=BLUE, label="steer")
    axes[2].plot(d.sim_time, d.speed / 10, color=GREY, label="speed / 10")
    axes[2].set_ylabel("steer, speed/10")
    axes[2].legend()
    axes[2].set_xlabel("simulation time [s]")
    save(fig, out, "bend_run18.png")


def make_all(runs_dir, rows, out):
    comparison_bars(rows, out)
    speed_tracking(runs_dir, out)
    heading_vs_kp(runs_dir, out)
    smoothness_tradeoff(rows, out)
    startup(runs_dir, out)
    control_period(runs_dir, rows, out)
    bend(runs_dir, out)
