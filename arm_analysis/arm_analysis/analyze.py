# Copyright 2026 Gokay Sarac
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Evaluate recorded experiments: metrics table (Markdown) and comparison plots (PNG).

  ros2 run arm_analysis analyze_experiments bags/reach_and_payload_* --out docs/results
"""

import argparse
import os
from typing import Dict, List

from arm_analysis import metrics
from arm_analysis.bag_reader import read_run, Run
import matplotlib
matplotlib.use('Agg')  # files only, no display needed
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Categorical colours in a fixed order per actuator (identity follows the actuator, not the
# rank, so every plot uses the same colour for the same actuator).
ACTUATOR_ORDER = ['ideal', 'dc_gearmotor', 'series_elastic', 'pneumatic_muscle']
ACTUATOR_COLOR = {
    'ideal': '#257de0',             # blue
    'dc_gearmotor': '#f47230',      # orange
    'series_elastic': '#00b894',    # aqua
    'pneumatic_muscle': '#f2a600',  # yellow
}
ACTUATOR_NAME = {
    'ideal': 'Ideal torque source',
    'dc_gearmotor': 'DC gearmotor',
    'series_elastic': 'Series-elastic',
    'pneumatic_muscle': 'Pneumatic muscles',
}
TEXT = '#191919'
TEXT_SECONDARY = '#666666'
GRID = '#e7e7e7'
EVENT_SHADE = '#f3f3f3'
JOINT_TITLE = {'shoulder_pitch_joint': 'Shoulder', 'elbow_joint': 'Elbow'}

# Thresholds used by the metrics [rad]
RECOVERY_BAND = 0.02      # payload recovery: back within 0.02 rad (~1.1 deg)
MOVE_TAIL = 0.5           # s after a move still counted as "during motion"


def style_axes(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_SECONDARY, labelsize=9)
    ax.yaxis.label.set_color(TEXT_SECONDARY)
    ax.xaxis.label.set_color(TEXT_SECONDARY)
    ax.title.set_color(TEXT)


def shade_payload(ax, run: Run):
    ons, offs = run.event_times('payload_on'), run.event_times('payload_off')
    for on, off in zip(ons, offs):
        ax.axvspan(on, off, color=EVENT_SHADE, zorder=0, linewidth=0)


def metrics_segment_types():
    return ('hold', 'move', 'payload_on', 'payload_off')


def compute_metrics(run: Run) -> Dict[str, List[float]]:
    """Per-joint metrics, each a list with one value per joint."""
    moves = metrics.segments_of(run.events, 'move')
    move_mask = np.zeros_like(run.t, dtype=bool)
    for start, end in moves:
        move_mask |= metrics.window(run.t, start, end + MOVE_TAIL)
    # Holds that directly follow a move: the arm should come to rest at the target there.
    ordered = [(t, e) for t, e in run.events if e.get('type') in metrics_segment_types()]
    holds_after_move = [(t, t + float(e.get('duration', 0.0)))
                        for (t, e), (_, prev) in zip(ordered[1:], ordered[:-1])
                        if e.get('type') == 'hold' and prev.get('type') == 'move']
    payload_on = run.event_times('payload_on')
    payload_off = run.event_times('payload_off')
    # Hold right after the payload is removed: the integral term built up while carrying the
    # load now pushes the other way until it has unwound.
    after_off = [(t, t + float(e.get('duration', 0.0)))
                 for (t, e), (_, prev) in zip(ordered[1:], ordered[:-1])
                 if e.get('type') == 'hold' and prev.get('type') == 'payload_off']

    out: Dict[str, List[float]] = {k: [] for k in (
        'move_rms', 'move_max', 'hold_residual', 'payload_max', 'payload_end',
        'payload_recovery', 'after_payload_max', 'tau_joint_max', 'tau_gap_rms', 'work')}
    for j in range(len(run.joints)):
        e = run.error[:, j]
        out['move_rms'].append(metrics.rms(e[move_mask]))
        out['move_max'].append(metrics.max_abs(e[move_mask]))
        # Largest remaining error at the end of the holds that follow a move.
        residuals = [metrics.end_value(run.t, e, end) for _, end in holds_after_move]
        out['hold_residual'].append(float(np.nanmax(residuals)) if residuals else float('nan'))
        out['after_payload_max'].append(
            metrics.max_abs(e[metrics.window(run.t, *after_off[0])]) if after_off
            else float('nan'))
        if payload_on and payload_off:
            on, off = payload_on[0], payload_off[0]
            mask = metrics.window(run.t, on, off)
            out['payload_max'].append(metrics.max_abs(e[mask]))
            out['payload_end'].append(metrics.end_value(run.t, e, off))
            out['payload_recovery'].append(
                metrics.recovery_time(run.t, e, on, off, RECOVERY_BAND))
        else:
            for k in ('payload_max', 'payload_end', 'payload_recovery'):
                out[k].append(float('nan'))
        tau_cmd = run.actuator[:, j, 0]
        tau_joint = run.actuator[:, j, 1]
        out['tau_joint_max'].append(metrics.max_abs(tau_joint))
        out['tau_gap_rms'].append(metrics.rms(tau_cmd - tau_joint))
        q_dot = np.interp(run.t_act, run.t, run.velocity[:, j])
        out['work'].append(metrics.positive_work(run.t_act, tau_joint, q_dot))
    return out


def fmt(value: float, digits: int = 3, unit: str = '') -> str:
    if value is None or np.isnan(value):
        return 'not within window'
    return f'{value:.{digits}f}{unit}'


def write_markdown(runs: List[Run], results: Dict[str, Dict], path: str):
    joints = runs[0].joints
    lines = ['# Experiment results', '',
             'Generated by `ros2 run arm_analysis analyze_experiments`. '
             'Angles in rad, torques in N·m, energy in J. Same controller and gains for all runs.',
             '']
    header = ('| Actuator | RMS error during moves | Max error during moves | '
              'Residual error after moves | Max deviation with payload | Error at end of payload |'
              ' Recovery to ±0.02 rad | Max error after payload removed | Max delivered torque |'
              ' RMS(requested − delivered) | Positive work |')
    for j, joint in enumerate(joints):
        lines += [f'## {JOINT_TITLE.get(joint, joint)}', '', header,
                  '|' + '---|' * 11]
        for run in runs:
            r = results[run.label]
            lines.append(
                f"| {ACTUATOR_NAME.get(run.label, run.label)} | {fmt(r['move_rms'][j])} | "
                f"{fmt(r['move_max'][j])} | {fmt(r['hold_residual'][j])} | "
                f"{fmt(r['payload_max'][j])} | {fmt(r['payload_end'][j])} | "
                f"{fmt(r['payload_recovery'][j], 2, ' s')} | {fmt(r['after_payload_max'][j])} | "
                f"{fmt(r['tau_joint_max'][j], 1)} | "
                f"{fmt(r['tau_gap_rms'][j], 2)} | {fmt(r['work'][j], 1)} |")
        lines.append('')
    lines += ['Definitions:',
              f'- *During moves*: from the start of each move until {MOVE_TAIL} s after its end.',
              '- *Residual error*: largest mean |error| over the last 0.2 s of the holds that '
              'follow a move.',
              '- *After payload removed*: largest |error| in the hold after the payload is '
              'taken away (the integral term unwinding).',
              '- *Payload*: 1 kg weight applied at the hand; deviation and end error are measured '
              'while it is applied.',
              '- *Positive work*: integral of max(τ·q̇, 0), energy delivered to the joint.', '']
    with open(path, 'w') as f:
        f.write('\n'.join(lines))


def plot_run(run: Run, path: str):
    color = ACTUATOR_COLOR.get(run.label, ACTUATOR_COLOR['ideal'])
    fig, axes = plt.subplots(3, len(run.joints), figsize=(11, 7.5), sharex=True)
    for j, joint in enumerate(run.joints):
        ax_q, ax_e, ax_t = axes[0, j], axes[1, j], axes[2, j]
        for ax in (ax_q, ax_e, ax_t):
            shade_payload(ax, run)
            style_axes(ax)
        ax_q.plot(run.t, run.reference[:, j], color=TEXT_SECONDARY, linewidth=1.2,
                  linestyle='--', label='Reference')
        ax_q.plot(run.t, run.position[:, j], color=color, linewidth=1.6, label='Measured')
        ax_q.set_title(JOINT_TITLE.get(joint, joint), fontsize=11, loc='left')
        ax_q.set_ylabel('Angle [rad]')
        ax_e.plot(run.t, run.error[:, j], color=color, linewidth=1.4)
        ax_e.axhline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        ax_e.set_ylabel('Error [rad]')
        ax_t.plot(run.t_act, run.actuator[:, j, 0], color=TEXT_SECONDARY, linewidth=1.0,
                  linestyle='--', label='Requested')
        ax_t.plot(run.t_act, run.actuator[:, j, 1], color=color, linewidth=1.4,
                  label='Delivered')
        ax_t.set_ylabel('Torque [N·m]')
        ax_t.set_xlabel('Time [s]')
        if j == 0:
            ax_q.legend(frameon=False, fontsize=9, loc='upper right')
            ax_t.legend(frameon=False, fontsize=9, loc='upper right')
    fig.suptitle(f'{ACTUATOR_NAME.get(run.label, run.label)}: reach + 1 kg payload '
                 '(grey band = payload applied)', x=0.01, ha='left', color=TEXT, fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_comparison(runs: List[Run], path: str, signal: str, t_range=None, title=''):
    joints = runs[0].joints
    fig, axes = plt.subplots(len(joints), 1, figsize=(10, 6), sharex=True)
    for j, joint in enumerate(joints):
        ax = axes[j]
        shade_payload(ax, runs[0])
        style_axes(ax)
        for run in runs:
            color = ACTUATOR_COLOR.get(run.label, TEXT_SECONDARY)
            if signal == 'error':
                ax.plot(run.t, run.error[:, j], color=color, linewidth=1.4,
                        label=ACTUATOR_NAME.get(run.label, run.label))
            else:  # delivered torque
                ax.plot(run.t_act, run.actuator[:, j, 1], color=color, linewidth=1.4,
                        label=ACTUATOR_NAME.get(run.label, run.label))
        ax.axhline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        ax.set_ylabel('Error [rad]' if signal == 'error' else 'Delivered torque [N·m]')
        ax.set_title(JOINT_TITLE.get(joint, joint), fontsize=11, loc='left')
        if t_range:
            ax.set_xlim(*t_range)
            mask = metrics.window(runs[0].t, *t_range)
            if signal == 'error' and mask.any():
                values = np.concatenate([r.error[metrics.window(r.t, *t_range), j]
                                         for r in runs])
                pad = 0.1 * (values.max() - values.min() + 1e-6)
                ax.set_ylim(values.min() - pad, values.max() + pad)
    axes[0].legend(frameon=False, fontsize=9, ncol=4, loc='upper left',
                   bbox_to_anchor=(0.0, 1.32))
    axes[-1].set_xlabel('Time [s]')
    fig.suptitle(title, x=0.01, ha='left', color=TEXT, fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bags', nargs='+', help='rosbag2 directories')
    parser.add_argument('--out', default='results', help='output directory')
    args = parser.parse_args(argv)

    runs = [read_run(b) for b in args.bags]
    runs.sort(key=lambda r: ACTUATOR_ORDER.index(r.label)
              if r.label in ACTUATOR_ORDER else len(ACTUATOR_ORDER))
    os.makedirs(args.out, exist_ok=True)

    results = {run.label: compute_metrics(run) for run in runs}
    write_markdown(runs, results, os.path.join(args.out, 'results.md'))
    for run in runs:
        plot_run(run, os.path.join(args.out, f'run_{run.label}.png'))
    plot_comparison(runs, os.path.join(args.out, 'compare_tracking_error.png'), 'error',
                    title='Tracking error, same controller, four actuators '
                          '(grey band = 1 kg payload)')
    on = runs[0].event_times('payload_on')
    off = runs[0].event_times('payload_off')
    if on and off:
        plot_comparison(runs, os.path.join(args.out, 'compare_payload.png'), 'error',
                        t_range=(on[0] - 0.5, off[0] + 2.0),
                        title='Payload disturbance: 1 kg applied at the hand, then removed')
    plot_comparison(runs, os.path.join(args.out, 'compare_delivered_torque.png'), 'torque',
                    title='Torque delivered to the joint')

    with open(os.path.join(args.out, 'results.md')) as f:
        print(f.read())
    print(f'Plots written to {args.out}')


if __name__ == '__main__':
    main()
