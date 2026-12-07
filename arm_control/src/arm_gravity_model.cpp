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

#include "arm_control/arm_gravity_model.hpp"

#include <cmath>

namespace arm_control
{

ArmGravityModel::ArmGravityModel(const ArmGravityParams & params)
{
  set_params(params);
}

bool ArmGravityModel::set_params(const ArmGravityParams & p)
{
  const double values[] = {p.gravity, p.upper_arm_mass, p.upper_arm_com, p.upper_arm_length,
    p.forearm_mass, p.forearm_com, p.hand_mass, p.hand_com};
  for (double v : values) {
    if (!std::isfinite(v) || v < 0.0) {
      return false;
    }
  }
  gravity_ = p.gravity;
  // Everything distal to the elbow acts on the shoulder through the upper arm length.
  a1_ = p.upper_arm_mass * p.upper_arm_com + (p.forearm_mass + p.hand_mass) * p.upper_arm_length;
  a2_ = p.forearm_mass * p.forearm_com + p.hand_mass * p.hand_com;
  return true;
}

void ArmGravityModel::torques(
  double q_shoulder, double q_elbow, double & tau_shoulder, double & tau_elbow) const
{
  // q_shoulder + q_elbow is the forearm's absolute angle from the vertical.
  const double s1 = std::sin(q_shoulder);
  const double s12 = std::sin(q_shoulder + q_elbow);
  tau_elbow = gravity_ * a2_ * s12;
  tau_shoulder = gravity_ * a1_ * s1 + tau_elbow;
}

}  // namespace arm_control
