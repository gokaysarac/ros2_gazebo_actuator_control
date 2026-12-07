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

#include "actuator_models/dc_gearmotor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace actuator_models
{

const std::vector<std::string> & DcGearmotor::parameter_names()
{
  static const std::vector<std::string> names = {
    "torque_constant", "gear_ratio", "gear_efficiency", "winding_resistance", "supply_voltage",
    "current_limit", "current_time_constant", "coulomb_friction", "viscous_friction",
    "friction_velocity_eps"};
  return names;
}

bool DcGearmotor::params_from_map(const ParameterMap & map, Params & p, std::string & error)
{
  const std::vector<double *> targets = {
    &p.drive.torque_constant, &p.drive.gear_ratio, &p.drive.gear_efficiency,
    &p.drive.winding_resistance, &p.drive.supply_voltage, &p.drive.current_limit,
    &p.current_time_constant, &p.coulomb_friction, &p.viscous_friction,
    &p.friction_velocity_eps};
  if (!read_parameters(map, parameter_names(), targets, error)) {
    return false;
  }
  if (!p.drive.valid() || !(p.current_time_constant > 0.0) || !(p.coulomb_friction >= 0.0) ||
    !(p.viscous_friction >= 0.0) || !(p.friction_velocity_eps > 0.0))
  {
    error = "dc_gearmotor: parameters must be positive (friction >= 0, efficiency <= 1)";
    return false;
  }
  return true;
}

DcGearmotor::DcGearmotor(const Params & params)
: params_(params)
{
  if (!params_.drive.valid()) {
    throw std::invalid_argument("DcGearmotor: invalid motor drive parameters");
  }
}

double DcGearmotor::friction_torque(double q_dot) const
{
  return params_.coulomb_friction * std::tanh(q_dot / params_.friction_velocity_eps) +
         params_.viscous_friction * q_dot;
}

void DcGearmotor::reset(double, double q_dot, double joint_torque)
{
  double i_low = 0.0, i_high = 0.0;
  params_.drive.current_bounds(q_dot, i_low, i_high);
  current_ = std::clamp(joint_torque / params_.drive.torque_per_amp(), i_low, i_high);
  voltage_ = params_.drive.winding_resistance * current_ +
    params_.drive.torque_constant * params_.drive.gear_ratio * q_dot;
}

double DcGearmotor::update(double torque_command, double, double q_dot, double dt)
{
  double i_low = 0.0, i_high = 0.0;
  params_.drive.current_bounds(q_dot, i_low, i_high);

  // Inner current loop: reference from the torque command, limited by what the supply
  // voltage and the driver allow at the present speed.
  const double i_ref = std::clamp(torque_command / params_.drive.torque_per_amp(), i_low, i_high);
  if (dt > 0.0) {
    // Exact discretisation of the first-order lag (stable for any dt).
    const double alpha = 1.0 - std::exp(-dt / params_.current_time_constant);
    current_ += alpha * (i_ref - current_);
  }
  current_ = std::clamp(current_, i_low, i_high);
  voltage_ = params_.drive.winding_resistance * current_ +
    params_.drive.torque_constant * params_.drive.gear_ratio * q_dot;

  return params_.drive.torque_per_amp() * current_ - friction_torque(q_dot);
}

double DcGearmotor::aux(int index) const
{
  return index == 0 ? current_ : (index == 1 ? voltage_ : 0.0);
}

const char * DcGearmotor::aux_name(int index) const
{
  return index == 0 ? "current_A" : (index == 1 ? "voltage_V" : "unused");
}

}  // namespace actuator_models
