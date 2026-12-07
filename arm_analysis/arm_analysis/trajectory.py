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

"""Reference trajectories for the arm experiments (no ROS dependency)."""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

SEGMENT_TYPES = ('hold', 'move', 'payload_on', 'payload_off')


def min_jerk(q0: float, q1: float, duration: float, t: float) -> Tuple[float, float]:
    """
    Minimum-jerk interpolation from q0 to q1 (Flash & Hogan 1985).

    s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = t / duration.
    Position, velocity and acceleration are continuous; velocity and acceleration are
    zero at both ends. Peak velocity is 1.875 * (q1 - q0) / duration.
    Returns (position, velocity).
    """
    if duration <= 0.0 or t >= duration:
        return q1, 0.0
    if t <= 0.0:
        return q0, 0.0
    tau = t / duration
    s = tau ** 3 * (10.0 - 15.0 * tau + 6.0 * tau ** 2)
    s_dot = 30.0 * tau ** 2 * (1.0 - tau) ** 2 / duration
    return q0 + (q1 - q0) * s, (q1 - q0) * s_dot


@dataclass
class Segment:
    """One step of an experiment."""

    kind: str                       # hold | move | payload_on | payload_off (YAML key: type)
    duration: float = 0.0
    target: Optional[List[float]] = None
    mass: float = 0.0


@dataclass
class ExperimentPlan:
    """A sequence of segments evaluated as a function of time since the start."""

    segments: List[Segment]
    start: List[float]
    rate: float = 200.0
    # Derived: start time and start position of every segment.
    _t0: List[float] = field(default_factory=list, init=False)
    _q0: List[List[float]] = field(default_factory=list, init=False)

    def __post_init__(self):
        t, q = 0.0, list(self.start)
        for seg in self.segments:
            if seg.kind not in SEGMENT_TYPES:
                raise ValueError(f'unknown segment type {seg.kind!r}')
            if seg.kind == 'move':
                if seg.target is None or len(seg.target) != len(q):
                    raise ValueError('move needs a target with one value per joint')
                if seg.duration <= 0.0:
                    raise ValueError('move needs a positive duration')
            self._t0.append(t)
            self._q0.append(list(q))
            t += seg.duration
            if seg.kind == 'move':
                q = list(seg.target)

    @classmethod
    def from_dict(cls, config: dict, start: List[float]) -> 'ExperimentPlan':
        segments = [Segment(kind=s['type'], duration=float(s.get('duration', 0.0)),
                            target=[float(v) for v in s['target']] if 'target' in s else None,
                            mass=float(s.get('mass', 0.0)))
                    for s in config['segments']]
        return cls(segments=segments, start=list(start), rate=float(config.get('rate', 200.0)))

    @property
    def total_duration(self) -> float:
        return self._t0[-1] + self.segments[-1].duration if self.segments else 0.0

    def segment_index(self, t: float) -> int:
        """Index of the segment active at time t (instantaneous segments are skipped)."""
        index = 0
        for i, t0 in enumerate(self._t0):
            if t >= t0:
                index = i
        return index

    def reference(self, t: float) -> Tuple[List[float], List[float]]:
        """Joint position and velocity reference at time t since the start."""
        i = self.segment_index(t)
        seg = self.segments[i]
        q0 = self._q0[i]
        if seg.kind != 'move':
            return list(q0), [0.0] * len(q0)
        pos, vel = [], []
        for a, b in zip(q0, seg.target):
            p, v = min_jerk(a, b, seg.duration, t - self._t0[i])
            pos.append(p)
            vel.append(v)
        return pos, vel

    def segment_start(self, index: int) -> float:
        return self._t0[index]
