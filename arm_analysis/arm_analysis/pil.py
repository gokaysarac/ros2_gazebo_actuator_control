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
Processor-in-the-loop evaluation: control law on the PC vs. on the microcontroller.

  ros2 run arm_analysis analyze_pil --pc bags/reach_and_payload_ideal
      --mcu bags/reach_and_payload_ideal_mcu [--benchmark bags/pil/benchmark.csv]
      --out docs/results/pil

Writes pil_results.md (tracking + timing + stability margins), pil_tracking.png and
pil_timing.png.
"""

import argparse
import os

from ament_index_python.packages import get_package_share_directory
from arm_analysis.analyze import compute_metrics, JOINT_TITLE, shade_payload, style_axes
from arm_analysis.analyze import TEXT, TEXT_SECONDARY
from arm_analysis.bag_reader import read_run, Run
from arm_analysis.margins import loop_margins
import matplotlib
matplotlib.use('Agg')  # files only, no display needed
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

PC_COLOR = '#257de0'    # categorical slot 1
MCU_COLOR = '#f47230'   # categorical slot 2
GRID_DARK = '#c4c4c4'   # raw signal behind its average

# Joint inertia about each axis with the arm extended [kg*m^2], the worst case used for
# the gain design (comment in arm_control/config/controllers.yaml, Phase 3 study note).
JOINT_INERTIA = {'shoulder_pitch_joint': 0.426, 'elbow_joint': 0.061}


ONSET_THRESHOLD = 0.005   # rad, error change that marks "the payload has taken effect"


def reference_period(run: Run):
    """Median time between reference updates [s] (the experiment runner publishes at 200 Hz)."""
    changes = np.flatnonzero(np.any(np.abs(np.diff(run.reference, axis=0)) > 1e-9, axis=1))
    return float(np.median(np.diff(run.t[changes]))) if len(changes) > 1 else 0.0


def moving_average(x, samples):
    if samples <= 1:
        return x
    return np.convolve(x, np.ones(samples) / samples, mode='same')


def payload_onset(run: Run, event: str, joint: int = 1):
    """
    Return the time from a payload event until the error visibly reacts [s], or None.

    The payload command travels runner -> ROS -> bridge -> Gazebo, which is not
    synchronised with simulation time, so this differs from run to run.
    """
    times = run.event_times(event)
    if not times:
        return None
    after = run.t > times[0]
    e = run.error[after, joint]
    moved = np.flatnonzero(np.abs(e - e[0]) > ONSET_THRESHOLD)
    return float(run.t[after][moved[0]] - times[0]) if len(moved) else None


def load_gains():
    """PID gains per joint from the installed controllers.yaml (single source of truth)."""
    path = os.path.join(get_package_share_directory('arm_control'), 'config',
                        'controllers.yaml')
    with open(path) as f:
        params = yaml.safe_load(f)['arm_pid_controller']['ros__parameters']
    return params['gains']


def unique_replies(run: Run):
    """Rows of pil_state where a new MCU reply arrived (pil_state repeats per control cycle)."""
    replies = run.pil[:, run.pil_fields.index('replies')]
    new = np.concatenate([[True], np.diff(replies) > 0])
    return run.pil[new]


def timing_summary(run: Run):
    f = run.pil_fields
    age = run.pil[:, f.index('torque_age_ms')]
    rows = unique_replies(run)
    rtt = rows[:, f.index('round_trip_us')]
    compute = rows[:, f.index('mcu_compute_us')]
    replies = run.pil[-1, f.index('replies')] - run.pil[0, f.index('replies')]
    duration = run.t_pil[-1] - run.t_pil[0]
    return {
        'rate': replies / duration,
        'age': age, 'rtt': rtt[rtt > 0], 'compute': compute[compute > 0],
        'timeouts': run.pil[-1, f.index('timeouts')],
        'crc_errors': run.pil[-1, f.index('crc_errors')],
        'fault_cycles': int(np.sum(run.pil[:, f.index('fault')] > 0)),
        'cycles': len(age),
    }


def stats_text(x, scale=1.0, digits=2):
    return (f'{np.median(x) * scale:.{digits}f} / {np.percentile(x, 99) * scale:.{digits}f} / '
            f'{np.max(x) * scale:.{digits}f}')


def write_markdown(pc: Run, mcu: Run, timing, margins, benchmark, path):
    m_pc, m_mcu = compute_metrics(pc), compute_metrics(mcu)
    lines = ['# Processor-in-the-loop results', '',
             'Same experiment (reach + 1 kg payload, ideal actuator), control law on the PC '
             'vs. on the OpenRB-150 (SAMD21, 48 MHz, no FPU). Angles in rad.', '',
             '## Tracking', '',
             '| Joint | Metric | PC | MCU |', '|---|---|---|---|']
    names = [('move_rms', 'RMS error during moves'), ('move_max', 'Max error during moves'),
             ('hold_residual', 'Residual error after moves'),
             ('payload_max', 'Max deviation with payload'),
             ('payload_end', 'Error at end of payload')]
    for j, joint in enumerate(pc.joints):
        for key, label in names:
            lines.append(f'| {JOINT_TITLE.get(joint, joint)} | {label} | '
                         f'{m_pc[key][j]:.3f} | {m_mcu[key][j]:.3f} |')
    for event, label in [('payload_on', 'Payload takes effect after the event [ms]'),
                         ('payload_off', 'Payload removal takes effect after the event [ms]')]:
        a, b = payload_onset(pc, event), payload_onset(mcu, event)
        if a is not None and b is not None:
            lines.append(f'| Elbow | {label} | {a * 1e3:.0f} | {b * 1e3:.0f} |')
    lines += ['', 'The payload is applied through ROS and the Gazebo bridge, which are not '
              'synchronised with simulation time; the different onset delay (not the MCU) '
              'causes the spikes in the difference plot at payload on/off.']
    lines += ['', '## Timing (Gazebo run)', '',
              'median / 99th percentile / max', '',
              '| Quantity | Value |', '|---|---|',
              f"| Control loops closed by the MCU | {timing['rate']:.0f} per simulated second "
              f'(PC loop: 1000) |',
              f"| Round trip PC → MCU → PC [ms] | {stats_text(timing['rtt'], 1e-3)} |",
              '| MCU compute time of the control law [µs] | '
              f"{stats_text(timing['compute'], 1.0, 0)} |",
              f"| Age of the applied torque [ms] | {stats_text(timing['age'], 1.0, 1)} |",
              f"| Timeouts / CRC errors / fail-safe cycles | {timing['timeouts']:.0f} / "
              f"{timing['crc_errors']:.0f} / {timing['fault_cycles']} "
              f"(of {timing['cycles']} cycles) |"]
    if benchmark is not None:
        lines += [f'| Benchmark without Gazebo ({len(benchmark)} loops): round trip [ms] | '
                  f'{stats_text(benchmark[:, 0], 1e-3)} |',
                  f'| Benchmark: MCU compute [µs] | {stats_text(benchmark[:, 1], 1.0, 0)} |']
    lines += ['', '## Stability margins (PID + inertia, continuous time)', '',
              '| Joint | Crossover [rad/s] | Phase margin [deg] | Delay margin [ms] | '
              'Max measured delay [ms] |', '|---|---|---|---|---|']
    for joint, m in margins.items():
        lines.append(f'| {JOINT_TITLE.get(joint, joint)} | {m.crossover:.1f} | '
                     f'{m.phase_margin:.1f} | {m.delay_margin * 1e3:.0f} | '
                     f"{np.max(timing['age']):.1f} |")
    lines += ['', 'Torque age = simulation time between the measurement the MCU used and the '
              'control cycle that applied its torque (round trip + waiting for the next '
              '1 ms control cycle).', '']
    with open(path, 'w') as f:
        f.write('\n'.join(lines))


def plot_tracking(pc: Run, mcu: Run, path):
    period = reference_period(pc)
    fig, axes = plt.subplots(len(pc.joints), 2, figsize=(11, 6), sharex=True,
                             gridspec_kw={'width_ratios': [3, 2]})
    for j, joint in enumerate(pc.joints):
        ax, ax_d = axes[j]
        for a in (ax, ax_d):
            shade_payload(a, pc)
            style_axes(a)
            a.axhline(0.0, color=TEXT_SECONDARY, linewidth=0.8)
        ax.plot(pc.t, pc.error[:, j], color=PC_COLOR, linewidth=1.6, label='PID on the PC')
        ax.plot(mcu.t, mcu.error[:, j], color=MCU_COLOR, linewidth=1.2,
                label='PID on the OpenRB-150')
        ax.set_ylabel('Error [rad]')
        ax.set_title(JOINT_TITLE.get(joint, joint), fontsize=11, loc='left')
        # Difference on a common time base (the two runs are sampled at different instants).
        # The reference changes in steps (every `period`), so each error has a sawtooth whose
        # phase differs between runs. The raw difference (light) contains it; the average
        # over one reference period (dark) shows what the MCU actually changes.
        diff = mcu.error[:, j] - np.interp(mcu.t, pc.t, pc.error[:, j])
        dt = float(np.median(np.diff(mcu.t)))
        samples = int(round(period / dt)) if dt > 0 else 1
        ax_d.plot(mcu.t, diff, color=GRID_DARK, linewidth=0.8, label='raw')
        ax_d.plot(mcu.t, moving_average(diff, samples), color=TEXT, linewidth=1.2,
                  label=f'mean over {period * 1e3:.0f} ms')
        ax_d.set_ylabel('MCU − PC [rad]')
        ax_d.set_title('Difference', fontsize=11, loc='left')
    axes[0][0].legend(frameon=False, fontsize=9, ncol=2, loc='upper left',
                      bbox_to_anchor=(0.0, 1.32))
    axes[0][1].legend(frameon=False, fontsize=9, ncol=2, loc='upper left',
                      bbox_to_anchor=(0.0, 1.32))
    for a in axes[-1]:
        a.set_xlabel('Time [s]')
    fig.suptitle('Tracking error, control law on the PC vs. on the microcontroller '
                 '(grey band = 1 kg payload)', x=0.01, ha='left', color=TEXT, fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_timing(timing, margins, path):
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.6))
    panels = [
        (timing['rtt'] * 1e-3, 'Round trip PC → MCU → PC [ms]', 60),
        (timing['compute'], 'MCU compute time of the control law [µs]', 40),
        (timing['age'], 'Age of the applied torque [ms]', None),
    ]
    for ax, (x, label, bins) in zip(axes, panels):
        style_axes(ax)
        if bins is None:
            # Torque age is quantised by the 1 ms control period: bars per value.
            values, counts = np.unique(np.round(x, 3), return_counts=True)
            ax.bar(values, counts / counts.sum() * 100, width=0.6, color=PC_COLOR,
                   edgecolor='white', linewidth=2)
        else:
            weights = np.full(len(x), 100.0 / max(len(x), 1))
            ax.hist(x, bins=bins, color=PC_COLOR, weights=weights, edgecolor='white',
                    linewidth=0.5)
        ax.set_xlabel(label)
        ax.set_ylabel('Share [%]')
        ax.grid(axis='x', visible=False)
    delay_margin_ms = min(m.delay_margin for m in margins.values()) * 1e3
    fig.suptitle(f'Link timing with the OpenRB-150 in the loop (delay margin of the joint '
                 f'loops: {delay_margin_ms:.0f} ms)', x=0.01, ha='left', color=TEXT,
                 fontsize=12)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pc', required=True, help='bag with control_location:=pc')
    parser.add_argument('--mcu', required=True, help='bag with control_location:=mcu')
    parser.add_argument('--benchmark', help='CSV from pil_benchmark --csv')
    parser.add_argument('--out', default='results/pil', help='output directory')
    args = parser.parse_args(argv)

    pc, mcu = read_run(args.pc), read_run(args.mcu)
    if len(mcu.pil) == 0:
        raise SystemExit(f'{args.mcu}: no /arm_pid_controller/pil_state recorded')
    os.makedirs(args.out, exist_ok=True)

    gains = load_gains()
    margins = {joint: loop_margins(JOINT_INERTIA[joint], g['kp'], g['ki'], g['kd'])
               for joint, g in gains.items() if joint in JOINT_INERTIA}
    timing = timing_summary(mcu)
    benchmark = None
    if args.benchmark:
        benchmark = np.loadtxt(args.benchmark, delimiter=',', skiprows=1, ndmin=2)

    write_markdown(pc, mcu, timing, margins, benchmark, os.path.join(args.out, 'pil_results.md'))
    plot_tracking(pc, mcu, os.path.join(args.out, 'pil_tracking.png'))
    plot_timing(timing, margins, os.path.join(args.out, 'pil_timing.png'))
    with open(os.path.join(args.out, 'pil_results.md')) as f:
        print(f.read())
    print(f'Plots written to {args.out}')


if __name__ == '__main__':
    main()
