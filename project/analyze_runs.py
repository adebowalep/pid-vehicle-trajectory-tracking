#!/usr/bin/env python3
"""Offline controller evaluation from archived telemetry. No CARLA needed.

  python3 analyze_runs.py                                   # all runs in runs/
  python3 analyze_runs.py --runs runs --csv ../reports/controller_comparison.csv \
                          --plots results/evaluation

Input per run (runs/<id>/): pid_telemetry.csv and pid_run_config.txt.
A run is VALID if its telemetry has at least MIN_ROWS rows; otherwise it stays in
the CSV with valid=False and empty metrics (run03 and run12 never logged data).

Metric definitions (t = sim_time in s from the telemetry, never the row index):
  RMSE(e)        sqrt(mean(e_i^2)) over samples.        "tw" = time weighted:
                 sqrt(sum(w_i e_i^2) / sum(w_i)), w_i = t_i - t_(i-1), i >= 1.
  MAE(e)         mean(|e_i|).
  speed error    speed_error = ref_speed - speed. "moving" keeps samples with
                 ref_speed > 0.5 m/s; "launch" additionally needs t > 8 s, which
                 drops the start-up transient. Both are reported, none is hidden.
  overshoot      "cruise": max(speed - 3 m/s) over samples whose reference is the constant
                 3 m/s target (all samples, so the start-up is included; "_after8s" excludes it).
                 "decel lag": max(speed - ref) while the planner lowers the target (ref in
                 0.5..3 m/s): the car is slower to slow down than the target is to drop.
  settling time  first launch only: time from the first sample with ref_speed >= 2.5
                 until speed stays within +-0.3 m/s (10 % of 3 m/s) of the reference
                 until the reference next drops below 2.5. NaN if it never does.
  steady state   "ss_speed_error_cruise": mean(ref - speed) over the part of each 3 m/s cruise
                 segment that is more than 10 s old, so restart transients are excluded
                 (positive = slower than the target; NaN if no segment lasts 10 s).
  stopped hold   "stopped_brake_frac": among samples with ref < 0.5 and speed < 0.1 m/s, the
                 fraction with brake >= 0.4 (the controller holds 0.5).
  bend           "heading_max_abs_rad" is the peak at the route's one sharp bend (x = 225-230 m);
                 "bend_recovery_s" is the time from that peak until abs(error) < 0.05 rad.
  steering       "steer_sign_changes": sign changes of the steer command while moving;
                 "max_steer_step": largest change between two consecutive samples.
  saturation     fraction of samples with steer |u| >= 1, throttle >= 0.999,
                 brake >= 0.999. (The 0.5 hold brake at standstill is not saturation.)
  variation      sum(|u_i - u_(i-1)|) / (t_end - t_start): command change per second.
  path length    sum(hypot(dx, dy)) of the logged (x, y) positions (m).
  cross-track    NOT computed: the logged cross_track_error is NaN in 99 % of samples (the car is
  error          rarely 'alongside' a segment of the short planned path) and the planned path
                 itself is not logged. A polyline rebuilt from the lookahead targets was tried
                 and rejected: it reads 3 m at standstill and ~5 m at the final bend (artefacts).
"""
import argparse
import csv
import glob
import math
import os

import numpy as np
import pandas as pd

MIN_ROWS = 10
LAUNCH_AFTER_S = 8.0
SETTLE_BAND = 0.3  # m/s
STEER_FIELDS = ("steer_kp", "steer_ki", "steer_kd")
SPEED_FIELDS = ("speed_kp", "speed_ki", "speed_kd")


def read_config(run):
    path = os.path.join(run, "pid_run_config.txt")
    cfg = {}
    if os.path.isfile(path):
        for line in open(path):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                cfg[k] = v
    cfg.setdefault("reference_clock", "frame")  # runs before the option existed
    return cfg


def read_telemetry(run):
    path = os.path.join(run, "pid_telemetry.csv")
    if not os.path.isfile(path):
        return None
    try:
        df = pd.read_csv(path)
    except Exception:
        return None
    return df.dropna(subset=["sim_time", "speed", "steer"]) if len(df) else None


def rmse(v, w=None):
    v = np.asarray(v, float)
    if v.size == 0:
        return float("nan")
    if w is None:
        return float(np.sqrt(np.mean(v * v)))
    w = np.asarray(w, float)
    return float(np.sqrt(np.sum(w * v * v) / np.sum(w))) if np.sum(w) > 0 else float("nan")


def mae(v):
    v = np.asarray(v, float)
    return float(np.mean(np.abs(v))) if v.size else float("nan")


def variation(t, u):
    span = float(t[-1] - t[0])
    return float(np.sum(np.abs(np.diff(u))) / span) if span > 0 else float("nan")


def steady_state_error(t, se, ref, settle_s=10.0):
    """Mean speed error in the part of each 3 m/s cruise segment that is more than settle_s
    seconds old (so the restart transient is excluded). NaN if no segment lasts that long."""
    cruise = ref >= 2.99
    picked = []
    start = None
    for k in range(len(t)):
        if cruise[k] and start is None:
            start = t[k]
        if not cruise[k]:
            start = None
        if cruise[k] and t[k] - start > settle_s:
            picked.append(se[k])
    return float(np.mean(picked)) if picked else float("nan")


def bend_recovery(t, he):
    """Seconds from the largest abs heading error until it first drops below 0.05 rad (NaN if never)."""
    k = int(np.argmax(np.abs(he)))
    back = np.where(np.abs(he[k:]) < 0.05)[0]
    return float(t[k + back[0]] - t[k]) if back.size else float("nan")


def settling_time(t, speed, ref):
    idx = np.where(ref >= 2.5)[0]
    if idx.size == 0:
        return float("nan")
    start = idx[0]
    end = len(t)
    for k in range(start, len(t)):
        if ref[k] < 2.5:
            end = k
            break
    ok = np.abs(speed[start:end] - ref[start:end]) <= SETTLE_BAND
    for k in range(len(ok)):
        if ok[k:].all():
            return float(t[start + k] - t[start])
    return float("nan")


def analyse(run):
    cfg = read_config(run)
    df = read_telemetry(run)
    row = {
        "run": os.path.basename(os.path.normpath(run)),
        "reference_clock": cfg["reference_clock"],
    }
    for f in STEER_FIELDS + SPEED_FIELDS:
        row[f] = cfg.get(f, "")
    row["lookahead_m"] = cfg.get("lookahead_m", "")
    if df is None or len(df) < MIN_ROWS:
        row.update(valid=False, samples=0 if df is None else len(df),
                   note="INVALID: no usable telemetry (simulator/client did not start)")
        return row

    t = df["sim_time"].to_numpy(float)
    w = np.diff(t, prepend=t[0])
    w[0] = 0.0
    he = df["heading_error"].to_numpy(float)
    ref = df["ref_speed"].to_numpy(float)
    sp = df["speed"].to_numpy(float)
    se = df["speed_error"].to_numpy(float)
    steer = df["steer"].to_numpy(float)
    thr = df["throttle"].to_numpy(float)
    brk = df["brake"].to_numpy(float)
    moving = ref > 0.5
    launch = moving & (t > LAUNCH_AFTER_S)
    late = t > LAUNCH_AFTER_S
    cruise = ref >= 2.99  # the constant 3 m/s target
    dsteer_dt = np.diff(steer)[np.diff(t) > 0] / np.diff(t)[np.diff(t) > 0]
    positive_dt = np.diff(t)[np.diff(t) > 0]

    row.update(
        valid=True,
        samples=len(df),
        duration_sim_s=round(float(t[-1] - t[0]), 2),
        median_dt_s=round(float(np.median(positive_dt)), 3),
        max_dt_s=round(float(np.max(np.diff(t))), 3),
        zero_dt_samples=int(np.sum(np.diff(t) <= 0)),
        gaps_over_1s=int(np.sum(np.diff(t) > 1.0)),
        heading_rmse_rad=rmse(he),
        heading_rmse_tw_rad=rmse(he[1:], w[1:]),
        heading_rmse_after8s_rad=rmse(he[late]),
        heading_mae_rad=mae(he),
        heading_max_abs_rad=float(np.max(np.abs(he))),
        speed_rmse_moving=rmse(se[moving]),
        speed_rmse_launch=rmse(se[launch]),
        speed_mae_moving=mae(se[moving]),
        speed_mae_launch=mae(se[launch]),
        max_speed=float(np.max(sp)),
        max_overshoot_cruise=float(max(0.0, np.max((sp - ref)[cruise]))) if cruise.any() else float("nan"),
        max_overshoot_cruise_after8s=float(max(0.0, np.max((sp - ref)[cruise & late]))) if (cruise & late).any() else float("nan"),
        max_decel_lag=float(max(0.0, np.max((sp - ref)[moving & ~cruise]))) if (moving & ~cruise).any() else float("nan"),
        settling_time_first_launch_s=settling_time(t, sp, ref),
        ss_speed_error_cruise=steady_state_error(t, se, ref),
        stopped_samples=int(np.sum((ref < 0.5) & (sp < 0.1))),
        stopped_brake_frac=float(np.mean(brk[(ref < 0.5) & (sp < 0.1)] >= 0.4)) if ((ref < 0.5) & (sp < 0.1)).any() else float("nan"),
        steer_sign_changes=int(np.sum(np.diff(np.sign(steer[moving][steer[moving] != 0])) != 0)),
        max_steer_step=float(np.max(np.abs(np.diff(steer)))),
        bend_recovery_s=bend_recovery(t, he),
        steer_sat_frac=float(np.mean(np.abs(steer) >= 1.0 - 1e-3)),
        throttle_sat_frac=float(np.mean(thr >= 0.999)),
        brake_sat_frac=float(np.mean(brk >= 0.999)),
        brake_active_frac=float(np.mean(brk > 1e-3)),
        both_pedals_samples=int(np.sum((thr > 1e-3) & (brk > 1e-3))),
        max_abs_steer=float(np.max(np.abs(steer))),
        steer_variation_per_s=variation(t, steer),
        steer_rate_rms_per_s=rmse(dsteer_dt),
        throttle_variation_per_s=variation(t, thr),
        logged_cte_samples=int(df["cross_track_error"].notna().sum()),
        path_length_m=float(np.sum(np.hypot(np.diff(df["x"]), np.diff(df["y"])))),
        stuck_samples=int(np.sum((sp < 0.1) & (ref >= 1) & (thr > 0.9))),
        note="",
    )
    return row


# Offline objective used to re-rank archived runs (lower is better). Each term is divided by
# the same term of the reference run, so a run equal to the reference scores 1.0.
OBJECTIVE_WEIGHTS = {
    "heading_rmse_rad": 0.30,
    "speed_rmse_launch": 0.25,
    "steer_variation_per_s": 0.10,
    "max_overshoot_cruise": 0.20,
    "path_length_m": 0.15,  # inverted: covering less route than the reference costs more
}
OVERSHOOT_FLOOR = 0.25  # m/s, so a zero-overshoot run does not give a division by ~0


def objective(row, ref):
    """Weighted, normalised cost of one valid run against a reference run. A stalled run
    (stuck samples) gets +10: a controller that stops moving is never an improvement."""
    if not row["valid"]:
        return float("nan")
    cost = 0.0
    for key, weight in OBJECTIVE_WEIGHTS.items():
        num, den = row[key], ref[key]
        if key == "max_overshoot_cruise":
            num, den = max(num, OVERSHOOT_FLOOR), max(den, OVERSHOOT_FLOOR)
        if key == "path_length_m":
            num, den = den, num
        cost += weight * num / den
    return cost + (10.0 if row["stuck_samples"] >= 10 else 0.0)


def rank(rows, reference="run02"):
    ref = next(r for r in rows if r["run"] == reference and r["valid"])
    scored = [(objective(r, ref), r) for r in rows if r["valid"] and r["reference_clock"] == "sim"]
    return sorted(scored, key=lambda p: p[0])


def analyse_all(runs_dir):
    runs = sorted(d for d in glob.glob(os.path.join(runs_dir, "run*")) if os.path.isdir(d))
    return [analyse(r) for r in runs]


def write_csv(rows, path):
    fields = []
    for r in rows:
        for k in r:
            if k not in fields:
                fields.append(k)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in rows:
            writer.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    print("wrote", path, "(%d runs, %d invalid)" % (len(rows), sum(not r["valid"] for r in rows)))


def gains_label(r):
    return "%s/%s/%s | %s/%s/%s" % tuple(str(r[f]) for f in STEER_FIELDS + SPEED_FIELDS)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", default=os.path.join(here, "runs"))
    ap.add_argument("--csv", default=os.path.join(here, "..", "reports", "controller_comparison.csv"))
    ap.add_argument("--plots", help="folder for the evaluation figures")
    ap.add_argument("--rank", action="store_true", help="print the offline objective ranking")
    args = ap.parse_args()
    if not os.path.isdir(args.runs):
        raise SystemExit("runs folder not found: %s" % args.runs)
    rows = analyse_all(args.runs)
    if not rows:
        raise SystemExit("no runs found in %s" % args.runs)
    write_csv(rows, args.csv)
    if args.rank:
        print("offline ranking against run02 (lower is better; NOT closed-loop tuning):")
        for cost, r in rank(rows):
            print("  %-6s J=%.3f  gains %s" % (r["run"], cost, gains_label(r)))
    if args.plots:
        import evaluation_plots
        evaluation_plots.make_all(args.runs, rows, args.plots)


if __name__ == "__main__":
    main()
