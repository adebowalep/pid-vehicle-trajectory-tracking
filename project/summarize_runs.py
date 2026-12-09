#!/usr/bin/env python3
"""Markdown comparison table from runs/<id>/pid_telemetry.csv + pid_run_config.txt."""
import csv, math, os, sys

def load(run):
    rows = list(csv.DictReader(open(os.path.join(run, "pid_telemetry.csv"))))
    cfg = dict(l.strip().split("=", 1) for l in open(os.path.join(run, "pid_run_config.txt")) if "=" in l)
    return rows, cfg

def rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float("nan")

print("| run | clock | steer Kp/Ki/Kd | speed Kp/Ki/Kd | cycles | speed RMSE moving (m/s) | speed RMSE after launch (m/s) | max speed (m/s) | heading RMSE (rad) | stuck samples | max x |")
print("|---|---|---|---|---|---|---|---|---|---|---|")
for run in sys.argv[1:]:
    if not os.path.exists(os.path.join(run, "pid_telemetry.csv")):
        continue
    rows, c = load(run)
    if len(rows) < 10:
        print("| %s | INVALID: no telemetry logged (simulator/client failed to start) |" % os.path.basename(run.rstrip("/")) + " |" * 9)
        continue
    g = lambda r, k: float(r[k])
    moving = [g(r, "speed_error") for r in rows if g(r, "ref_speed") > 0.5]
    steady = [g(r, "speed_error") for r in rows if g(r, "ref_speed") > 0.5 and g(r, "sim_time") > 8.0]
    stuck = sum(1 for r in rows if g(r, "speed") < 0.1 and g(r, "ref_speed") >= 1 and g(r, "throttle") > 0.9)
    print("| %s | %s | %s/%s/%s | %s/%s/%s | %d | %.2f | %.2f | %.2f | %.3f | %d | %.0f |" % (
        os.path.basename(run.rstrip("/")), c.get("reference_clock", "frame"),
        c["steer_kp"], c["steer_ki"], c["steer_kd"], c["speed_kp"], c["speed_ki"], c["speed_kd"],
        len(rows), rms(moving), rms(steady), max(g(r, "speed") for r in rows),
        rms([g(r, "heading_error") for r in rows]), stuck, max(g(r, "x") for r in rows)))
