"""Plot scenario_runner CSV files (offline, no ROS needed).

Usage: ros2 run rov_control plot_results <run.csv> [<run.csv> ...]
Writes <run>.png next to each CSV: depth, heading, wrench commands and disturbances.
When the CSV has a surge column, a speed panel and force.x are added.
When a route was followed (segment column), <run>_xy.png is the horizontal track.
"""

import os
import sys

import matplotlib
import numpy as np

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def _has(data, name):
    return name in data.dtype.names


def plot(csv_path):
    data = np.genfromtxt(csv_path, delimiter=',', names=True)
    t = data['t']
    has_surge = _has(data, 'u')
    fig, ax = plt.subplots(5 if has_surge else 4, 1, figsize=(9, 12 if has_surge else 10),
                           sharex=True)
    ax[0].plot(t, data['depth'], label='depth (ground truth)')
    ax[0].plot(t, data['depth_ref'], '--', label='reference (prefiltered)')
    ax[0].plot(t, data['depth_target'], ':', label='setpoint')
    ax[0].invert_yaxis()
    ax[0].set_ylabel('depth [m]')
    ax[1].plot(t, np.degrees(np.unwrap(data['yaw'])), label='heading (ground truth)')
    ref = np.degrees(np.unwrap(np.nan_to_num(data['heading_ref'])))
    ax[1].plot(t, ref, '--', label='reference (prefiltered)')
    ax[1].set_ylabel('heading [deg]')
    row = 2
    if has_surge:
        ax[2].plot(t, data['u'], label='surge speed (body)')
        ax[2].plot(t, data['surge_ref'], '--', label='reference')
        ax[2].plot(t, data['surge_target'], ':', label='setpoint')
        ax[2].set_ylabel('speed [m/s]')
        row = 3
    ax[row].plot(t, data['cmd_fz'], label='force.z command')
    ax[row].plot(t, data['ach_fz'], ':', label='force.z achieved (allocator)')
    ax[row].plot(t, data['dist_fz'], label='disturbance force z (world)')
    if has_surge:
        ax[row].plot(t, data['cmd_fx'], label='force.x command')
        if _has(data, 'dist_fx'):
            ax[row].plot(t, data['dist_fx'], label='disturbance force x (world)')
    ax[row].set_ylabel('force [N]')
    ax[row + 1].plot(t, data['cmd_mz'], label='torque.z command')
    ax[row + 1].plot(t, data['ach_mz'], ':', label='torque.z achieved')
    ax[row + 1].plot(t, data['dist_mz'], label='disturbance torque z')
    ax[row + 1].set_ylabel('torque [N m]')
    ax[row + 1].set_xlabel('time [s, simulation]')
    for a in ax:
        a.grid(True)
        a.legend(loc='best', fontsize=8)
    fig.suptitle(os.path.basename(csv_path))
    fig.tight_layout()
    out = os.path.splitext(csv_path)[0] + '.png'
    fig.savefig(out, dpi=110)
    plt.close(fig)
    outs = [out]
    if has_surge and _has(data, 'segment') and np.isfinite(data['segment']).any():
        outs.append(_plot_track(csv_path, data))
    return outs


def _plot_track(csv_path, data):
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.plot(data['x'], data['y'], label='ground track')
    ax.scatter(data['x'][0], data['y'][0], marker='o', label='start')
    ax.scatter(data['x'][-1], data['y'][-1], marker='x', label='end')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x [m, world]')
    ax.set_ylabel('y [m, world]')
    ax.grid(True)
    ax.legend(loc='best', fontsize=8)
    ax.set_title(os.path.basename(csv_path))
    fig.tight_layout()
    out = os.path.splitext(csv_path)[0] + '_xy.png'
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    for path in sys.argv[1:]:
        for out in plot(path):
            print(out)


if __name__ == '__main__':
    main()
