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

from arm_analysis.trajectory import ExperimentPlan, min_jerk
import pytest


def test_min_jerk_boundary_conditions():
    assert min_jerk(0.0, 1.0, 2.0, 0.0) == (0.0, 0.0)
    assert min_jerk(0.0, 1.0, 2.0, 2.0) == (1.0, 0.0)
    p, v = min_jerk(0.0, 1.0, 2.0, 1.0)  # midpoint
    assert p == pytest.approx(0.5)
    assert v == pytest.approx(1.875 / 2.0)  # peak velocity 1.875 * delta / T


def test_min_jerk_velocity_matches_position_derivative():
    h = 1e-6
    for t in (0.1, 0.4, 0.73):
        p_plus, _ = min_jerk(0.2, -0.6, 0.9, t + h)
        p_minus, _ = min_jerk(0.2, -0.6, 0.9, t - h)
        _, v = min_jerk(0.2, -0.6, 0.9, t)
        assert v == pytest.approx((p_plus - p_minus) / (2 * h), rel=1e-6)


def make_plan():
    config = {'rate': 100.0, 'segments': [
        {'type': 'hold', 'duration': 1.0},
        {'type': 'move', 'target': [1.0, 0.5], 'duration': 2.0},
        {'type': 'payload_on', 'mass': 1.0},
        {'type': 'hold', 'duration': 1.0},
    ]}
    return ExperimentPlan.from_dict(config, start=[0.0, 0.0])


def test_plan_reference_and_timing():
    plan = make_plan()
    assert plan.total_duration == pytest.approx(4.0)
    assert plan.reference(0.5) == ([0.0, 0.0], [0.0, 0.0])
    pos, vel = plan.reference(2.0)  # middle of the move
    assert pos == pytest.approx([0.5, 0.25])
    assert vel[0] > 0.0
    assert plan.reference(3.5)[0] == pytest.approx([1.0, 0.5])
    assert plan.segment_index(3.5) == 3      # payload_on (zero length) is passed over
    assert plan.segment_start(2) == pytest.approx(3.0)


def test_invalid_segments_are_rejected():
    with pytest.raises(ValueError):
        ExperimentPlan.from_dict({'segments': [{'type': 'jump'}]}, start=[0.0, 0.0])
    with pytest.raises(ValueError):
        ExperimentPlan.from_dict({'segments': [{'type': 'move', 'target': [1.0]}]},
                                 start=[0.0, 0.0])
