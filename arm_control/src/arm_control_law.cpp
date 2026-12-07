// Copyright 2026 Gokay Sarac
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "arm_control/arm_control_law.hpp"

#include <cmath>

namespace arm_control
{

bool ArmControlLaw::set_gains(const PidGains (& gains)[kJoints])
{
  // Validate all joints first, so a bad set never leaves the law half-updated.
  for (std::size_t i = 0; i < kJoints; ++i) {
    if (!gains_valid(gains[i])) {
      return false;
    }
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    pids_[i].set_gains(gains[i]);
  }
  return true;
}

bool ArmControlLaw::set_gravity_compensation(const ArmGravityParams & params, double scale)
{
  gravity_enabled_ = false;
  if (!std::isfinite(scale) || !gravity_model_.set_params(params)) {
    return false;
  }
  gravity_scale_ = scale;
  gravity_enabled_ = true;
  return true;
}

void ArmControlLaw::reset()
{
  for (auto & pid : pids_) {
    pid.reset();
  }
}

void ArmControlLaw::gravity_torques(
  const double (& q)[kJoints], double (& tau)[kJoints]) const
{
  tau[0] = 0.0;
  tau[1] = 0.0;
  if (gravity_enabled_) {
    // Feedforward from the *measured* configuration: it cancels the actual gravity load.
    gravity_model_.torques(q[0], q[1], tau[0], tau[1]);
    tau[0] *= gravity_scale_;
    tau[1] *= gravity_scale_;
  }
}

void ArmControlLaw::compute(const Input & in, Output & out)
{
  gravity_torques(in.q, out.tau_gravity);
  for (std::size_t i = 0; i < kJoints; ++i) {
    out.error[i] = in.q_ref[i] - in.q[i];
    // e_dot = q_dot_ref - q_dot. Both velocities are given (reference) or measured, so
    // nothing is differentiated numerically and a position step causes no derivative kick.
    out.error_dot[i] = in.q_dot_ref[i] - in.q_dot[i];
    out.tau[i] = pids_[i].update(out.error[i], out.error_dot[i], in.dt, out.tau_gravity[i]);
    out.saturated[i] = pids_[i].saturated();
  }
}

}  // namespace arm_control
