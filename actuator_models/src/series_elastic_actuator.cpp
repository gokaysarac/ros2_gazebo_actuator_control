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

#include "actuator_models/series_elastic_actuator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace actuator_models
{

const std::vector<std::string> & SeriesElasticActuator::parameter_names()
{
  static const std::vector<std::string> names = {
    "torque_constant", "gear_ratio", "gear_efficiency", "winding_resistance", "supply_voltage",
    "current_limit", "spring_stiffness", "spring_damping", "motor_inertia", "motor_damping",
    "torque_kp", "torque_ki", "active_damping", "substeps"};
  return names;
}

bool SeriesElasticActuator::params_from_map(
  const ParameterMap & map, Params & p, std::string & error)
{
  const std::vector<double *> targets = {
    &p.drive.torque_constant, &p.drive.gear_ratio, &p.drive.gear_efficiency,
    &p.drive.winding_resistance, &p.drive.supply_voltage, &p.drive.current_limit,
    &p.spring_stiffness, &p.spring_damping, &p.motor_inertia, &p.motor_damping, &p.torque_kp,
    &p.torque_ki, &p.active_damping, &p.substeps};
  if (!read_parameters(map, parameter_names(), targets, error)) {
    return false;
  }
  const double non_negative[] = {p.spring_damping, p.motor_damping, p.torque_kp, p.torque_ki,
    p.active_damping};
  bool ok = p.drive.valid() && p.spring_stiffness > 0.0 && p.motor_inertia > 0.0 &&
    p.substeps >= 1.0;
  for (double v : non_negative) {
    ok = ok && std::isfinite(v) && v >= 0.0;
  }
  if (!ok) {
    error = "series_elastic: stiffness, inertia and drive must be positive, gains >= 0, "
      "substeps >= 1";
    return false;
  }
  return true;
}

SeriesElasticActuator::SeriesElasticActuator(const Params & params)
: params_(params), substeps_(static_cast<int>(std::lround(std::max(1.0, params.substeps))))
{
  if (!params_.drive.valid() || !(params_.spring_stiffness > 0.0) ||
    !(params_.motor_inertia > 0.0))
  {
    throw std::invalid_argument("SeriesElasticActuator: invalid parameters");
  }
}

double SeriesElasticActuator::spring_torque(double q, double q_dot) const
{
  return params_.spring_stiffness * (theta_ - q) + params_.spring_damping * (omega_ - q_dot);
}

void SeriesElasticActuator::reset(double q, double q_dot, double joint_torque)
{
  // Pre-load the spring so that it already carries the requested torque.
  theta_ = q + joint_torque / params_.spring_stiffness;
  omega_ = q_dot;
  torque_integral_ = 0.0;
  motor_torque_ = joint_torque;
  last_deflection_ = theta_ - q;
}

double SeriesElasticActuator::update(double torque_command, double q, double q_dot, double dt)
{
  if (!(dt > 0.0)) {
    return spring_torque(q, q_dot);
  }

  const MotorDrive & drive = params_.drive;
  const double torque_per_amp = drive.torque_per_amp();
  const double h = dt / substeps_;

  // Torque loop integral, updated once per control cycle (the actuator's own controller
  // would also run at about this rate). Clamped to the motor's peak torque (anti-windup).
  const double peak_torque = torque_per_amp * drive.current_limit;
  const double torque_error = torque_command - spring_torque(q, q_dot);
  torque_integral_ = std::clamp(
    torque_integral_ + params_.torque_ki * torque_error * dt, -peak_torque, peak_torque);

  for (int k = 0; k < substeps_; ++k) {
    // Joint assumed to move at constant velocity during the control period.
    const double q_k = q + q_dot * (k * h);
    const double tau_s = params_.spring_stiffness * (theta_ - q_k) +
      params_.spring_damping * (omega_ - q_dot);

    const double tau_m_desired = torque_command +
      params_.torque_kp * (torque_command - tau_s) + torque_integral_ -
      params_.active_damping * (omega_ - q_dot);

    // Motor drive limits depend on the motor speed (omega is already at the output side).
    double i_low = 0.0, i_high = 0.0;
    drive.current_bounds(omega_, i_low, i_high);
    motor_torque_ = std::clamp(tau_m_desired, torque_per_amp * i_low, torque_per_amp * i_high);

    // Semi-implicit Euler: velocity first, then position with the new velocity.
    const double omega_dot =
      (motor_torque_ - tau_s - params_.motor_damping * omega_) / params_.motor_inertia;
    omega_ += h * omega_dot;
    theta_ += h * omega_;
  }

  const double q_end = q + q_dot * dt;
  last_deflection_ = theta_ - q_end;
  return spring_torque(q_end, q_dot);
}

double SeriesElasticActuator::aux(int index) const
{
  return index == 0 ? last_deflection_ : (index == 1 ? motor_torque_ : 0.0);
}

const char * SeriesElasticActuator::aux_name(int index) const
{
  return index == 0 ? "spring_deflection_rad" : (index == 1 ? "motor_torque_Nm" : "unused");
}

}  // namespace actuator_models
