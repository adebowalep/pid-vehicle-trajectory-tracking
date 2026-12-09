"""Plot and summarise PID logs.

  python3 plot_pid.py                                  show plots for ./ logs
  python3 plot_pid.py --save figures                   save PNGs (no display needed)
  python3 plot_pid.py --run runs/run01 --save figures  plot an archived run
  python3 plot_pid.py --compare runs/run01 runs/run02 --save figures
"""
import argparse
import os

import matplotlib
import pandas as pd

STEER_COLUMNS = ['Iteration', 'Error Steering', 'Steering Output']
THROTTLE_COLUMNS = ['Iteration', 'Error Throttle', 'Brake Output', 'Throttle Output']


def read_log(path, columns):
    """Read a space separated log, dropping incomplete or non-numeric rows."""
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise SystemExit(f'No data in {path}. Run the simulator first.')
    df = pd.read_csv(path, sep=r'\s+', header=None, names=columns,
                     usecols=range(len(columns)))
    return df.apply(pd.to_numeric, errors='coerce').dropna()


def read_telemetry(run):
    path = os.path.join(run, 'pid_telemetry.csv')
    if not os.path.isfile(path):
        return None
    df = pd.read_csv(path).dropna(subset=['iteration', 'speed', 'steer'])
    return df if len(df) else None


def finish(plt, fig, save, name):
    fig.tight_layout()
    if save:
        target = os.path.join(save, name + '.png')
        fig.savefig(target, dpi=130)
        plt.close(fig)
        print('wrote', target)


def panels(plt, df, x, groups, title):
    """One stacked subplot per (y label, [(column, legend), ...]) group."""
    fig, axes = plt.subplots(len(groups), 1, sharex=True, squeeze=False,
                             figsize=(10, 3 * len(groups)))
    for ax, (ylabel, series) in zip(axes[:, 0], groups):
        for column, label in series:
            ax.plot(df[x].to_numpy(), df[column].to_numpy(), label=label, linewidth=1)
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right')
    axes[0, 0].set_title(title)
    axes[-1, 0].set_xlabel('Control iteration (not elapsed time)')
    return fig


def plot_run(plt, run, save):
    steer = read_log(os.path.join(run, 'steer_pid_data.txt'), STEER_COLUMNS)
    speed = read_log(os.path.join(run, 'throttle_pid_data.txt'), THROTTLE_COLUMNS)

    fig = panels(plt, steer, 'Iteration', [
        ('heading error [rad]', [('Error Steering', 'heading error')]),
        ('steer command [-]', [('Steering Output', 'steer output')])], 'Steering')
    finish(plt, fig, save, 'steering')

    fig = panels(plt, speed, 'Iteration', [
        ('speed error [m/s]', [('Error Throttle', 'desired - actual')]),
        ('pedal command [-]', [('Throttle Output', 'throttle'),
                               ('Brake Output', 'brake')])], 'Longitudinal')
    finish(plt, fig, save, 'longitudinal')

    t = read_telemetry(run)
    if t is None:
        return
    fig = panels(plt, t, 'iteration', [
        ('speed [m/s]', [('ref_speed', 'reference'), ('speed', 'actual')])],
        'Reference and actual speed')
    finish(plt, fig, save, 'speed_tracking')
    for prefix, name in (('speed', 'longitudinal'), ('steer', 'steering')):
        fig = panels(plt, t, 'iteration', [
            ('contribution [-]', [(f'{prefix}_p', 'P'), (f'{prefix}_i', 'I'),
                                  (f'{prefix}_d', 'D')])],
            f'PID contributions: {name} (before saturation)')
        finish(plt, fig, save, f'{name}_pid_terms')
    if t['cross_track_error'].notna().any():
        fig = panels(plt, t, 'iteration', [
            ('cross-track error [m]', [('cross_track_error', '+ = right of path')])],
            'Cross-track error (only where the car is alongside the path)')
        finish(plt, fig, save, 'cross_track_error')


def metrics(run):
    """Summary numbers for one run, using only valid control cycles."""
    t = read_telemetry(run)
    if t is None:
        return None
    t = t[t['status'] == 'ok']
    if not len(t):
        return None

    def rmse(series):
        return float((series.dropna() ** 2).mean() ** 0.5)

    gap = ((t['target_x'] - t['x']) ** 2 + (t['target_y'] - t['y']) ** 2) ** 0.5
    return {
        'run': os.path.basename(os.path.normpath(run)),
        'cycles': len(t),
        'speed_rmse_mps': rmse(t['speed_error']),
        'speed_max_abs_mps': float(t['speed_error'].abs().max()),
        'heading_rmse_rad': rmse(t['heading_error']),
        'heading_max_abs_rad': float(t['heading_error'].abs().max()),
        'cte_rmse_m': rmse(t['cross_track_error']),
        'cte_samples': int(t['cross_track_error'].notna().sum()),
        'aim_point_distance_median_m': float(gap.median()),
        'steer_saturated_pct': float((t['steer'].abs() >= 1.0).mean() * 100),
        'pedal_saturated_pct': float(((t['throttle'] >= 1.0) | (t['brake'] >= 1.0)).mean() * 100),
        'steer_mean_change': float(t['steer'].diff().abs().mean()),
    }


def compare(plt, runs, save):
    """Overlay archived runs against simulation time (seconds). Missing or empty logs are reported."""
    loaded = []
    for run in runs:
        t = read_telemetry(run)
        name = os.path.basename(os.path.normpath(run))
        if t is None or 'sim_time' not in t:
            print(f'WARNING: {run}: no usable pid_telemetry.csv, left out of the comparison')
            continue
        loaded.append((name, t))
    if not loaded:
        raise SystemExit('None of the given runs has usable telemetry.')
    figures = {
        'compare_heading_error': ('heading_error', 'heading error [rad]'),
        'compare_steer': ('steer', 'steer command [-1..1]'),
        'compare_speed_error': ('speed_error', 'speed error, reference - measured [m/s]'),
        'compare_speed': ('speed', 'speed [m/s]'),
        'compare_throttle': ('throttle', 'throttle [0..1]'),
    }
    for name, (column, ylabel) in figures.items():
        fig, ax = plt.subplots(figsize=(10, 4))
        for run_name, t in loaded:
            ax.plot(t['sim_time'].to_numpy(), t[column].to_numpy(), linewidth=1, label=run_name)
        if column == 'speed':
            ref = loaded[0][1]
            ax.plot(ref['sim_time'].to_numpy(), ref['ref_speed'].to_numpy(), 'k--', linewidth=0.8,
                    label=f'reference ({loaded[0][0]})')
        ax.set_xlabel('simulation time [s]')
        ax.set_ylabel(ylabel)
        ax.grid(True, alpha=0.3)
        ax.legend()
        finish(plt, fig, save, name)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--run', default='.', help='folder with the logs')
    parser.add_argument('--save', help='folder for PNG files (headless)')
    parser.add_argument('--compare', nargs='+', help='run folders to overlay')
    args = parser.parse_args()

    if args.save:
        matplotlib.use('Agg')
        os.makedirs(args.save, exist_ok=True)
    import matplotlib.pyplot as plt

    runs = args.compare or [args.run]
    if args.compare:
        compare(plt, runs, args.save)
    else:
        plot_run(plt, args.run, args.save)

    rows = [m for m in (metrics(run) for run in runs) if m]
    if rows:
        table = pd.DataFrame(rows)
        print(table.T.to_string(header=False))
        if args.save:
            table.to_csv(os.path.join(args.save, 'metrics.csv'), index=False)

    if not args.save:
        plt.show()


if __name__ == '__main__':
    main()
