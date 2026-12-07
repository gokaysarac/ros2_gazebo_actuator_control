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
Animated GIF of one recorded experiment: the arm seen from the side, plus its signals.

    ros2 run arm_analysis animate_run <bag> --out docs/media/overview.gif

Everything drawn comes from data, nothing is hand-placed:
- Geometry from the robot description (arm_description/urdf/arm.urdf.xacro): joint origins
  and axes give the kinematic chain, link visuals (boxes, cylinders, spheres) are projected
  onto the x-z plane (side view, the plane in which both pitch joints move).
- Motion from the bag: measured joint angles (solid arm) and the reference (dashed ghost),
  the payload while it is applied, and the actuator's internal signals if it has any.
"""

import argparse
from dataclasses import dataclass
import math
import os
from typing import Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import matplotlib
matplotlib.use('Agg')
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from .analyze import (ACTUATOR_NAME, shade_payload, style_axes,  # noqa: E402
                      TEXT, TEXT_SECONDARY)
from .bag_reader import read_run, Run  # noqa: E402

# Identity colours (categorical palette of the project, fixed order). In this figure they
# mark the two joints and the two muscles of the elbow.
SHOULDER_COLOR = '#257de0'
ELBOW_COLOR = '#f47230'
FLEXOR_COLOR = '#00b894'
EXTENSOR_COLOR = '#f2a600'
BODY_COLOR = '#d9d9d9'      # torso and pedestal
HAND_COLOR = '#4a4a4a'
GHOST_COLOR = '#9a9a9a'     # reference pose
PAYLOAD_COLOR = '#191919'

PAYLOAD_SIZE = 0.07         # m, edge of the square drawn for the payload (display only)
VIEW_MARGIN = 0.1           # m, free space around the reachable workspace


@dataclass
class Shape:
    """A link visual in the side view: polygon (x, z) or circle (centre, radius)."""

    link: str
    polygon: Optional[np.ndarray] = None   # (K, 2) in link coordinates
    center: Optional[np.ndarray] = None    # (2,)
    radius: float = 0.0


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    origin: np.ndarray      # (2,) x, z in the parent frame
    axis_y: float           # +1 / -1: rotation about +y / -y; 0 for fixed joints


def _floats(text: str) -> List[float]:
    return [float(v) for v in text.split()]


def load_side_view(urdf_xml: str) -> Tuple[List[Joint], List[Shape]]:
    """Kinematic chain and link shapes in the x-z plane from a URDF string."""
    root = ET.fromstring(urdf_xml)
    joints, shapes = [], []
    for j in root.findall('joint'):
        origin = j.find('origin')
        xyz = _floats(origin.get('xyz', '0 0 0')) if origin is not None else [0, 0, 0]
        rpy = _floats(origin.get('rpy', '0 0 0')) if origin is not None else [0, 0, 0]
        if any(abs(a) > 1e-9 for a in rpy):
            raise ValueError(f'joint {j.get("name")}: rotated origins are not supported')
        axis_y = 0.0
        if j.get('type') == 'revolute':
            axis = _floats(j.find('axis').get('xyz'))
            if abs(axis[0]) > 1e-9 or abs(axis[2]) > 1e-9:
                raise ValueError(f'joint {j.get("name")}: only pitch joints (axis y) supported')
            axis_y = math.copysign(1.0, axis[1])
        joints.append(Joint(j.get('name'), j.find('parent').get('link'),
                            j.find('child').get('link'), np.array([xyz[0], xyz[2]]), axis_y))

    for link in root.findall('link'):
        for visual in link.findall('visual'):
            origin = visual.find('origin')
            xyz = _floats(origin.get('xyz', '0 0 0')) if origin is not None else [0, 0, 0]
            rpy = _floats(origin.get('rpy', '0 0 0')) if origin is not None else [0, 0, 0]
            center = np.array([xyz[0], xyz[2]])
            geom = visual.find('geometry')[0]
            name = link.get('name')
            if geom.tag == 'box':
                sx, _, sz = _floats(geom.get('size'))
                shapes.append(Shape(name, polygon=_rectangle(center, sx, sz)))
            elif geom.tag == 'cylinder':
                r, length = float(geom.get('radius')), float(geom.get('length'))
                if abs(abs(rpy[0]) - math.pi / 2) < 1e-6:
                    # axis along y (a joint housing): seen end-on, a circle
                    shapes.append(Shape(name, center=center, radius=r))
                else:
                    shapes.append(Shape(name, polygon=_rectangle(center, 2 * r, length)))
            elif geom.tag == 'sphere':
                shapes.append(Shape(name, center=center, radius=float(geom.get('radius'))))
    return joints, shapes


def _rectangle(center, width, height) -> np.ndarray:
    w, h = width / 2, height / 2
    return center + np.array([[-w, -h], [w, -h], [w, h], [-w, h]])


def _rotation(angle: float) -> np.ndarray:
    """Rotation about +y by `angle`, acting on (x, z) column vectors."""
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, s], [-s, c]])


Pose2D = Tuple[np.ndarray, np.ndarray]   # position (2,), rotation (2, 2)


def link_poses(joints: List[Joint], q: Dict[str, float]) -> Dict[str, Pose2D]:
    """World pose (position, rotation) of every link for joint angles q [rad]."""
    poses = {}
    children = {j.child for j in joints}
    for j in joints:
        if j.parent not in children:
            poses[j.parent] = (np.zeros(2), np.eye(2))   # root link at the world origin
    pending = list(joints)
    while pending:
        for j in list(pending):
            if j.parent in poses:
                p, r = poses[j.parent]
                local = _rotation(j.axis_y * q.get(j.name, 0.0))
                poses[j.child] = (p + r @ j.origin, r @ local)
                pending.remove(j)
    return poses


def chain_points(joints: List[Joint], poses) -> np.ndarray:
    """Positions of the revolute joints and the chain's last frame (the end effector)."""
    pts = [poses[j.child][0] for j in joints if j.axis_y != 0.0]
    leaf = [j.child for j in joints if j.child not in {k.parent for k in joints}]
    return np.array(pts + [poses[leaf[-1]][0]])


def interpolate(run: Run, t: np.ndarray):
    """Interpolate reference and position of every joint at times t."""
    ref = np.stack([np.interp(t, run.t, run.reference[:, i]) for i in range(len(run.joints))],
                   axis=1)
    pos = np.stack([np.interp(t, run.t, run.position[:, i]) for i in range(len(run.joints))],
                   axis=1)
    return ref, pos


def make_animation(run: Run, urdf_xml: str, out: str, fps: float, dpi: float):
    joints, shapes = load_side_view(urdf_xml)
    t_frames = np.arange(max(run.t[0], 0.0), run.t[-1], 1.0 / fps)
    ref, pos = interpolate(run, t_frames)
    ons, offs = run.event_times('payload_on'), run.event_times('payload_off')
    payload_mass = next((e.get('mass') for _, e in run.events
                         if e.get('type') == 'payload_on'), None)

    def q_of(row):
        return {name: row[i] for i, name in enumerate(run.joints)}

    # Workspace for the axis limits: every pose that occurs, measured and reference.
    all_pts = np.vstack([chain_points(joints, link_poses(joints, q_of(r)))
                         for r in np.vstack([pos, ref])])
    root_pts = np.vstack([s.polygon for s in shapes if s.polygon is not None
                          and s.link == shapes[0].link])
    # Horizontally the torso and the workspace; vertically only the workspace (the
    # pedestal below it carries no information and would shrink the arm).
    lo = all_pts.min(axis=0) - VIEW_MARGIN
    hi = all_pts.max(axis=0) + VIEW_MARGIN
    lo[0] = min(lo[0], root_pts[:, 0].min() - VIEW_MARGIN)
    hi[0] = max(hi[0], root_pts[:, 0].max() + VIEW_MARGIN)

    has_pressures = run.actuator_fields[2:4] == ['flexor_pressure_kPa',
                                                 'extensor_pressure_kPa']
    fig = plt.figure(figsize=(9.6, 4.8), dpi=dpi)
    grid = fig.add_gridspec(2 if has_pressures else 1, 2, width_ratios=[1.0, 1.25],
                            left=0.02, right=0.98, top=0.80, bottom=0.11, wspace=0.14,
                            hspace=0.55)
    ax_arm = fig.add_subplot(grid[:, 0])
    ax_q = fig.add_subplot(grid[0, 1])
    ax_p = fig.add_subplot(grid[1, 1], sharex=ax_q) if has_pressures else None

    model = ACTUATOR_NAME.get(run.label.replace('_mcu', ''), run.label)
    where = 'on the OpenRB-150' if run.label.endswith('_mcu') else 'on the PC'
    fig.suptitle(f'Recorded Gazebo run: {model}, PID {where}', x=0.03, ha='left',
                 color=TEXT, fontsize=12, fontweight='bold')
    fig.text(0.03, 0.895, 'Reach along minimum-jerk trajectories, then a '
             f'{payload_mass:g} kg object at the hand' if payload_mass else '',
             color=TEXT_SECONDARY, fontsize=9.5)

    # --- side view
    ax_arm.set_aspect('equal')
    ax_arm.set_xlim(lo[0], hi[0])
    ax_arm.set_ylim(lo[1], hi[1])
    ax_arm.axis('off')
    link_color = {}
    revolute = [j for j in joints if j.axis_y != 0.0]
    for j, color in zip(revolute, [SHOULDER_COLOR, ELBOW_COLOR]):
        link_color[j.child] = color
    patches = []
    for s in shapes:
        color = link_color.get(s.link, BODY_COLOR)
        if s.link not in link_color and s.link != shapes[0].link:
            color = HAND_COLOR
        if s.polygon is not None:
            patch = Polygon(s.polygon, closed=True, facecolor=color, edgecolor='white',
                            linewidth=1.0, zorder=2)
        else:
            patch = Circle(s.center, s.radius, facecolor=color, edgecolor='white',
                           linewidth=1.0, zorder=3)
        ax_arm.add_patch(patch)
        patches.append((s, patch))
    ghost, = ax_arm.plot([], [], linestyle=(0, (4, 3)), color=GHOST_COLOR, linewidth=1.5,
                         marker='o', markersize=4, zorder=4)
    payload = Polygon(_rectangle(np.zeros(2), PAYLOAD_SIZE, PAYLOAD_SIZE), closed=True,
                      facecolor=PAYLOAD_COLOR, zorder=5, visible=False)
    ax_arm.add_patch(payload)
    payload_label = ax_arm.text(0, 0, f'{payload_mass:g} kg' if payload_mass else '',
                                color=TEXT, fontsize=9, ha='left', va='center',
                                visible=False)
    clock = ax_arm.text(lo[0] + 0.02, hi[1] - 0.02, '', color=TEXT_SECONDARY, fontsize=10,
                        ha='left', va='top', family='monospace')
    ax_arm.text(lo[0] + 0.02, lo[1] + 0.03, 'dashed: reference', color=GHOST_COLOR,
                fontsize=8.5, ha='left', va='bottom')

    # --- joint angles
    for i, (name, color) in enumerate(zip(run.joints, [SHOULDER_COLOR, ELBOW_COLOR])):
        label = 'Shoulder' if i == 0 else 'Elbow'
        ax_q.plot(run.t, run.reference[:, i], color=color, linewidth=1.0,
                  linestyle=(0, (4, 3)), alpha=0.7)
        ax_q.plot(run.t, run.position[:, i], color=color, linewidth=2.0, label=label)
    ax_q.set_ylabel('Joint angle [rad]')
    ax_q.legend(loc='lower left', bbox_to_anchor=(0.0, 1.0), frameon=False, fontsize=8.5,
                ncol=2, labelcolor=TEXT_SECONDARY, borderaxespad=0.2)
    shade_payload(ax_q, run)
    style_axes(ax_q)
    cursors = [ax_q.axvline(0.0, color=TEXT, linewidth=1.0)]

    if ax_p is not None:
        elbow = run.joints.index('elbow_joint') if 'elbow_joint' in run.joints else -1
        ax_p.plot(run.t_act, run.actuator[:, elbow, 2], color=FLEXOR_COLOR, linewidth=2.0,
                  label='Flexor')
        ax_p.plot(run.t_act, run.actuator[:, elbow, 3], color=EXTENSOR_COLOR, linewidth=2.0,
                  label='Extensor')
        ax_p.set_ylabel('Elbow muscle\npressure [kPa]')
        ax_p.set_xlabel('Simulation time [s]')
        ax_p.legend(loc='lower left', bbox_to_anchor=(0.0, 1.0), frameon=False,
                    fontsize=8.5, ncol=2, labelcolor=TEXT_SECONDARY, borderaxespad=0.2)
        shade_payload(ax_p, run)
        style_axes(ax_p)
        cursors.append(ax_p.axvline(0.0, color=TEXT, linewidth=1.0))
    else:
        ax_q.set_xlabel('Simulation time [s]')
    ax_q.set_xlim(t_frames[0], run.t[-1])

    def update(k):
        t = t_frames[k]
        poses = link_poses(joints, q_of(pos[k]))
        for s, patch in patches:
            p, r = poses[s.link]
            if s.polygon is not None:
                patch.set_xy(p + s.polygon @ r.T)
            else:
                patch.set_center(p + r @ s.center)
        g = chain_points(joints, link_poses(joints, q_of(ref[k])))
        ghost.set_data(g[:, 0], g[:, 1])
        active = any(on <= t < off for on, off in zip(ons, offs))
        tip = chain_points(joints, poses)[-1]
        corner = tip + np.array([0.0, -PAYLOAD_SIZE / 2 - 0.01])
        payload.set_xy(_rectangle(corner, PAYLOAD_SIZE, PAYLOAD_SIZE))
        payload.set_visible(active)
        payload_label.set_position(corner + np.array([PAYLOAD_SIZE / 2 + 0.02, 0.0]))
        payload_label.set_visible(active)
        clock.set_text(f't = {t:4.1f} s')
        for c in cursors:
            c.set_xdata([t, t])
        return []

    anim = FuncAnimation(fig, update, frames=len(t_frames), blit=False)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    anim.save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return len(t_frames)


def default_urdf() -> str:
    import xacro
    path = os.path.join(get_package_share_directory('arm_description'), 'urdf',
                        'arm.urdf.xacro')
    return xacro.process_file(path).toxml()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('bag', help='rosbag2 directory of one experiment')
    parser.add_argument('--out', default='overview.gif', help='output GIF')
    parser.add_argument('--fps', type=float, default=12.0,
                        help='frames per second (playback in real time)')
    parser.add_argument('--dpi', type=float, default=90.0, help='resolution')
    args = parser.parse_args(argv)
    frames = make_animation(read_run(args.bag), default_urdf(), args.out, args.fps, args.dpi)
    size = os.path.getsize(args.out) / 1e6
    print(f'{args.out}: {frames} frames, {size:.1f} MB')


if __name__ == '__main__':
    main()
