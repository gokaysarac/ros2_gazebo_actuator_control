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

#include "actuator_models/pneumatic_muscle_pair.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace actuator_models
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
// Below this force-per-pressure [m^2] a muscle is treated as unable to pull.
constexpr double kMinForcePerPressure = 1e-9;
constexpr double kPaToKPa = 1e-3;
}  // namespace

const std::vector<std::string> & PneumaticMusclePair::parameter_names()
{
  static const std::vector<std::string> names = {
    "muscle_radius", "braid_angle", "contraction_factor", "rest_length", "initial_contraction",
    "pulley_radius", "max_pressure", "cocontraction_pressure", "pressure_time_constant",
    "joint_damping"};
  return names;
}

bool PneumaticMusclePair::params_from_map(
  const ParameterMap & map, Params & p, std::string & error)
{
  const std::vector<double *> targets = {
    &p.muscle_radius, &p.braid_angle, &p.contraction_factor, &p.rest_length,
    &p.initial_contraction, &p.pulley_radius, &p.max_pressure, &p.cocontraction_pressure,
    &p.pressure_time_constant, &p.joint_damping};
  if (!read_parameters(map, parameter_names(), targets, error)) {
    return false;
  }
  const bool ok = p.muscle_radius > 0.0 && p.braid_angle > 0.0 && p.braid_angle<kPi / 2.0 &&
      p.contraction_factor >= 1.0 && p.rest_length>0.0 && p.initial_contraction >= 0.0 &&
    p.initial_contraction<1.0 && p.pulley_radius>0.0 && p.max_pressure > 0.0 &&
    p.cocontraction_pressure >= 0.0 && p.cocontraction_pressure <= p.max_pressure &&
    p.pressure_time_constant > 0.0 && p.joint_damping >= 0.0;
  if (!ok) {
    error = "pneumatic_muscle: invalid geometry/pressure parameters "
      "(0 < braid_angle < pi/2, k >= 1, 0 <= P0 <= P_max, ...)";
    return false;
  }
  return true;
}

PneumaticMusclePair::PneumaticMusclePair(const Params & params)
: params_(params)
{
  if (!(params_.braid_angle > 0.0 && params_.braid_angle < kPi / 2.0) ||
    !(params_.muscle_radius > 0.0) || !(params_.rest_length > 0.0) ||
    !(params_.pulley_radius > 0.0) || !(params_.pressure_time_constant > 0.0))
  {
    throw std::invalid_argument("PneumaticMusclePair: invalid parameters");
  }
  const double tan_a = std::tan(params_.braid_angle);
  const double sin_a = std::sin(params_.braid_angle);
  a_ = 3.0 / (tan_a * tan_a);
  b_ = 1.0 / (sin_a * sin_a);
}

double PneumaticMusclePair::force_per_pressure(double contraction) const
{
  const double s = 1.0 - params_.contraction_factor * contraction;
  const double area = kPi * params_.muscle_radius * params_.muscle_radius;
  return std::max(0.0, area * (a_ * s * s - b_));
}

double PneumaticMusclePair::muscle_force(double pressure, double contraction) const
{
  return std::max(0.0, pressure) * force_per_pressure(contraction);
}

double PneumaticMusclePair::max_contraction() const
{
  return (1.0 - std::sqrt(b_ / a_)) / params_.contraction_factor;
}

double PneumaticMusclePair::static_torque(double q, double p_flexor, double p_extensor) const
{
  const double d = params_.pulley_radius * q / params_.rest_length;
  const double eps_f = params_.initial_contraction + d;
  const double eps_e = params_.initial_contraction - d;
  return params_.pulley_radius *
         (muscle_force(p_flexor, eps_f) - muscle_force(p_extensor, eps_e));
}

void PneumaticMusclePair::allocate_pressures(
  double torque_command, double q, double & p_f, double & p_e) const
{
  const double p_max = params_.max_pressure;
  const double d = params_.pulley_radius * q / params_.rest_length;
  const double c_f = force_per_pressure(params_.initial_contraction + d);
  const double c_e = force_per_pressure(params_.initial_contraction - d);
  const double target = torque_command / params_.pulley_radius;  // c_f*P_f - c_e*P_e [N]

  // 1. Symmetric split around the co-contraction pressure.
  const double p0 = params_.cocontraction_pressure;
  const double c_sum = c_f + c_e;
  const double dp = c_sum > kMinForcePerPressure ? (target - p0 * (c_f - c_e)) / c_sum : 0.0;
  p_f = p0 + dp;
  p_e = p0 - dp;

  // 2. If one pressure is out of range, fix it at the bound and solve for the other one.
  auto solve_flexor = [&](double pe) {
      return c_f > kMinForcePerPressure ? (target + c_e * pe) / c_f : 0.0;
    };
  auto solve_extensor = [&](double pf) {
      return c_e > kMinForcePerPressure ? (c_f * pf - target) / c_e : 0.0;
    };
  if (p_e < 0.0) {
    p_e = 0.0;
    p_f = solve_flexor(p_e);
  } else if (p_f < 0.0) {
    p_f = 0.0;
    p_e = solve_extensor(p_f);
  }
  if (p_f > p_max) {
    p_f = p_max;
    p_e = solve_extensor(p_f);
  } else if (p_e > p_max) {
    p_e = p_max;
    p_f = solve_flexor(p_e);
  }

  // 3. Torque beyond the muscles' capability: saturate both.
  p_f = std::clamp(p_f, 0.0, p_max);
  p_e = std::clamp(p_e, 0.0, p_max);
}

void PneumaticMusclePair::reset(double q, double, double joint_torque)
{
  allocate_pressures(joint_torque, q, p_flexor_, p_extensor_);
}

double PneumaticMusclePair::update(double torque_command, double q, double q_dot, double dt)
{
  double p_f_ref = 0.0, p_e_ref = 0.0;
  allocate_pressures(torque_command, q, p_f_ref, p_e_ref);
  if (dt > 0.0) {
    const double alpha = 1.0 - std::exp(-dt / params_.pressure_time_constant);
    p_flexor_ += alpha * (p_f_ref - p_flexor_);
    p_extensor_ += alpha * (p_e_ref - p_extensor_);
  }
  return static_torque(q, p_flexor_, p_extensor_) - params_.joint_damping * q_dot;
}

double PneumaticMusclePair::aux(int index) const
{
  return index == 0 ? p_flexor_ * kPaToKPa : (index == 1 ? p_extensor_ * kPaToKPa : 0.0);
}

const char * PneumaticMusclePair::aux_name(int index) const
{
  return index == 0 ? "flexor_pressure_kPa" :
         (index == 1 ? "extensor_pressure_kPa" : "unused");
}

}  // namespace actuator_models
