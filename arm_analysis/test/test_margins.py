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

import math

from arm_analysis.margins import loop_margins, open_loop
import pytest


def test_pd_loop_matches_analytic_phase_margin():
    # PD only: L = (kp + kd s) / (J s^2); its phase is atan2(kd*w, kp) - 180 deg,
    # so PM = atan2(kd*wc, kp).
    inertia, kp, kd = 0.5, 50.0, 6.0
    m = loop_margins(inertia, kp, 0.0, kd)
    assert abs(open_loop(m.crossover, inertia, kp, 0.0, kd)) == pytest.approx(1.0, rel=1e-6)
    expected_pm = math.degrees(math.atan2(kd * m.crossover, kp))
    assert m.phase_margin == pytest.approx(expected_pm, abs=1e-6)
    assert m.delay_margin == pytest.approx(math.radians(expected_pm) / m.crossover)


def test_integral_action_reduces_phase_margin():
    without = loop_margins(0.426, 61.0, 0.0, 9.2)
    with_i = loop_margins(0.426, 61.0, 15.0, 9.2)
    assert with_i.phase_margin < without.phase_margin
    assert with_i.delay_margin > 0.0


def test_no_crossover_raises():
    with pytest.raises(ValueError):
        loop_margins(1.0, 1e-9, 0.0, 1e-9, omega_min=1.0, omega_max=10.0)
