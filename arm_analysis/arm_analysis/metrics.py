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


"""Performance metrics of a recorded experiment (pure numpy, unit-tested)."""

from typing import Dict, List, Tuple

import numpy as np


def window(t: np.ndarray, start: float, end: float) -> np.ndarray:
    """Boolean mask of samples with start <= t < end."""
    return (t >= start) & (t < end)


def rms(x: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(x)))) if x.size else float('nan')


def max_abs(x: np.ndarray) -> float:
    return float(np.max(np.abs(x))) if x.size else float('nan')


def end_value(t: np.ndarray, x: np.ndarray, end: float, span: float = 0.2) -> float:
    """Mean of |x| over the last `span` seconds before `end` (a robust 'final value')."""
    mask = window(t, end - span, end)
    return float(np.mean(np.abs(x[mask]))) if mask.any() else float('nan')


def recovery_time(t: np.ndarray, x: np.ndarray, start: float, end: float,
                  band: float) -> float:
    """
    Time after `start` until |x| enters `band` and stays inside until `end`.

    NaN if it never settles inside the window.
    """
    mask = window(t, start, end)
    tt, xx = t[mask], np.abs(x[mask])
    outside = np.nonzero(xx > band)[0]
    if outside.size == 0:
        return 0.0
    last = outside[-1]
    if last + 1 >= tt.size:
        return float('nan')
    return float(tt[last + 1] - start)


def positive_work(t: np.ndarray, torque: np.ndarray, velocity: np.ndarray) -> float:
    """Mechanical energy delivered to the joint, integral of max(tau * q_dot, 0) dt [J]."""
    if t.size < 2:
        return 0.0
    power = np.maximum(torque * velocity, 0.0)
    return float(np.sum(0.5 * (power[1:] + power[:-1]) * np.diff(t)))


def segments_of(events: List[Tuple[float, Dict]], kind: str) -> List[Tuple[float, float]]:
    """(start, end) of every segment of type `kind` (end = start + duration)."""
    return [(t, t + float(e.get('duration', 0.0))) for t, e in events if e.get('type') == kind]
