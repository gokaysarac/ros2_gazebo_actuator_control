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

#include "actuator_models/actuator_model.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace actuator_models
{

bool read_parameters(
  const ParameterMap & map, const std::vector<std::string> & names,
  const std::vector<double *> & targets, std::string & error)
{
  std::string missing;
  for (std::size_t i = 0; i < names.size() && i < targets.size(); ++i) {
    const auto it = map.find(names[i]);
    if (it == map.end()) {
      missing += (missing.empty() ? "" : ", ") + names[i];
    } else {
      *targets[i] = it->second;
    }
  }
  if (!missing.empty()) {
    error = "missing parameters: " + missing;
    return false;
  }
  return true;
}

void MotorDrive::current_bounds(double q_dot, double & i_low, double & i_high) const
{
  const double back_emf = torque_constant * gear_ratio * q_dot;  // ke * w_motor [V]
  i_high = std::min(current_limit, (supply_voltage - back_emf) / winding_resistance);
  i_low = std::max(-current_limit, (-supply_voltage - back_emf) / winding_resistance);
  // Beyond the no-load speed both bounds have the same sign; keep the interval non-empty.
  if (i_low > i_high) {
    i_low = i_high = 0.5 * (i_low + i_high);
  }
}

bool MotorDrive::valid() const
{
  const double values[] = {torque_constant, gear_ratio, gear_efficiency, winding_resistance,
    supply_voltage, current_limit};
  for (double v : values) {
    if (!std::isfinite(v) || v <= 0.0) {
      return false;
    }
  }
  return gear_efficiency <= 1.0;
}

}  // namespace actuator_models
