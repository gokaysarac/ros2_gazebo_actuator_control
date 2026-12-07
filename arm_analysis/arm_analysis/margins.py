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
Stability margins of one joint loop (how much delay the PID can tolerate).

With gravity compensated, each joint is approximately a pure inertia, P(s) = 1 / (J s^2).
The PID (parallel form) is C(s) = kp + ki/s + kd s, so the open loop is

    L(s) = C(s) P(s) = (kd s^2 + kp s + ki) / (J s^3)

- Gain crossover wc: |L(j wc)| = 1
- Phase margin PM = 180 deg + angle L(j wc)
- A pure time delay T multiplies L by exp(-s T): gain unchanged, phase -wc*T. The loop
  becomes unstable when the extra phase reaches PM, so the delay margin is
      T_max = PM [rad] / wc
"""

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class LoopMargins:
    """Crossover and margins of one joint loop."""

    crossover: float      # rad/s
    phase_margin: float   # deg
    delay_margin: float   # s


def open_loop(omega, inertia, kp, ki, kd):
    """L(j omega) of the PID + inertia loop."""
    s = 1j * np.asarray(omega, dtype=float)
    return (kd * s ** 2 + kp * s + ki) / (inertia * s ** 3)


def loop_margins(inertia, kp, ki, kd, omega_min=1e-2, omega_max=1e5):
    """Gain crossover, phase margin and delay margin (bisection on log omega)."""
    def gain_minus_one(omega):
        return abs(open_loop(omega, inertia, kp, ki, kd)) - 1.0

    lo, hi = math.log(omega_min), math.log(omega_max)
    if gain_minus_one(math.exp(lo)) <= 0.0 or gain_minus_one(math.exp(hi)) >= 0.0:
        raise ValueError('no gain crossover in the search range')
    # |L| falls monotonically for this loop (integrator + double integrator plant).
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if gain_minus_one(math.exp(mid)) > 0.0:
            lo = mid
        else:
            hi = mid
    wc = math.exp(0.5 * (lo + hi))
    phase = math.degrees(np.angle(open_loop(wc, inertia, kp, ki, kd)))
    pm = 180.0 + phase
    return LoopMargins(crossover=wc, phase_margin=pm, delay_margin=math.radians(pm) / wc)
