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

#ifndef ACTUATOR_MODELS__DC_GEARMOTOR_HPP_
#define ACTUATOR_MODELS__DC_GEARMOTOR_HPP_

#include <string>
#include <vector>

#include "actuator_models/actuator_model.hpp"

namespace actuator_models
{

/**
 * Current-controlled DC motor with a gearbox (rigid actuator).
 *
 *   i_ref  = tau_cmd / (kt * N * eta)              torque command -> current reference
 *   i_ref  clamped to the voltage/current limits   (MotorDrive::current_bounds)
 *   di/dt  = (i_ref - i) / T_i                     closed current loop ~ first-order lag
 *   tau    = kt*N*eta * i - tau_c*tanh(q_dot/v_eps) - b*q_dot
 *
 * Friction (gearbox + bearings) is modelled at the joint: Coulomb (smoothed with tanh to
 * avoid chattering at zero speed) plus viscous. The driver does not know the friction, so
 * the outer position controller must compensate it (integral action).
 *
 * Not modelled: reflected rotor inertia N^2*J_rotor (the effort interface cannot add inertia
 * without differentiating the measured velocity), gear backlash, thermal effects.
 */
class DcGearmotor : public ActuatorModel
{
public:
  struct Params
  {
    MotorDrive drive;
    double current_time_constant{0.0};  ///< T_i [s], closed current-loop time constant
    double coulomb_friction{0.0};       ///< tau_c [N*m], at the joint
    double viscous_friction{0.0};       ///< b [N*m*s/rad], at the joint
    double friction_velocity_eps{0.0};  ///< v_eps [rad/s], tanh smoothing width
  };

  static const std::vector<std::string> & parameter_names();
  static bool params_from_map(const ParameterMap & map, Params & params, std::string & error);

  explicit DcGearmotor(const Params & params);

  const char * type() const override {return "dc_gearmotor";}
  void reset(double q, double q_dot, double joint_torque) override;
  double update(double torque_command, double q, double q_dot, double dt) override;
  double aux(int index) const override;
  const char * aux_name(int index) const override;

  double current() const {return current_;}
  double friction_torque(double q_dot) const;

private:
  Params params_;
  double current_{0.0};  // [A]
  double voltage_{0.0};  // [V], terminal voltage needed for the current at this speed
};

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__DC_GEARMOTOR_HPP_
