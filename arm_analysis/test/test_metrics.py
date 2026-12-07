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


from arm_analysis import metrics
import numpy as np
import pytest


def test_rms_and_max():
    x = np.array([3.0, -4.0])
    assert metrics.rms(x) == pytest.approx(np.sqrt(12.5))
    assert metrics.max_abs(x) == 4.0
    assert np.isnan(metrics.rms(np.array([])))


def test_end_value_uses_last_span():
    t = np.linspace(0.0, 1.0, 101)
    x = np.where(t >= 0.8, 2.0, 10.0)
    assert metrics.end_value(t, x, end=1.01, span=0.2) == pytest.approx(2.0)


def test_recovery_time():
    t = np.linspace(0.0, 2.0, 2001)
    x = np.exp(-t / 0.2)                       # first-order decay
    tr = metrics.recovery_time(t, x, 0.0, 2.0, band=0.05)
    assert tr == pytest.approx(0.2 * np.log(20.0), abs=2e-3)
    assert np.isnan(metrics.recovery_time(t, np.ones_like(t), 0.0, 2.0, band=0.5))
    assert metrics.recovery_time(t, np.zeros_like(t), 0.0, 2.0, band=0.5) == 0.0


def test_positive_work_counts_only_motoring():
    t = np.linspace(0.0, 1.0, 1001)
    torque = np.full_like(t, 2.0)
    assert metrics.positive_work(t, torque, np.full_like(t, 3.0)) == pytest.approx(6.0)
    assert metrics.positive_work(t, torque, np.full_like(t, -3.0)) == 0.0


def test_segments_of():
    events = [(1.0, {'type': 'move', 'duration': 0.5}), (1.5, {'type': 'hold', 'duration': 2}),
              (3.5, {'type': 'move', 'duration': 1.0})]
    assert metrics.segments_of(events, 'move') == [(1.0, 1.5), (3.5, 4.5)]
