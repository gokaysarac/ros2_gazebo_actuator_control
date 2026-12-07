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

#ifndef ACTUATOR_MODELS__SERIES_ELASTIC_ACTUATOR_HPP_
#define ACTUATOR_MODELS__SERIES_ELASTIC_ACTUATOR_HPP_

#include <string>
#include <vector>

#include "actuator_models/actuator_model.hpp"

namespace actuator_models
{

/**
 * Series-elastic actuator (SEA): geared motor -> torsional spring -> joint.
 *
 * All quantities are expressed at the joint (output) side of the gearbox:
 *   theta, omega   motor angle / velocity after the gearbox
 *   tau_s = k*(theta - q) + b_s*(omega - q_dot)          spring torque = joint torque
 *   J*omega_dot = tau_m - tau_s - b_m*omega               motor side dynamics
 *
 * The spring deflection (theta - q) is measured (encoders on both sides), so the spring is
 * also a torque sensor. Inner torque loop (runs inside the actuator):
 *   e     = tau_cmd - tau_s
 *   tau_m = tau_cmd + kp_t*e + ki_t*integral(e) - d_a*(omega - q_dot)
 * The feedforward tau_cmd gives the static torque, the PI term corrects spring-torque errors,
 * and d_a adds active damping of the motor/spring oscillation.
 * tau_m is limited by the motor drive (current and voltage limits).
 *
 * Why SEAs: low output impedance (safe contact, shock tolerance), torque sensing by the
 * spring, energy storage. Cost: lower torque bandwidth than a rigid actuator.
 *
 * The motor/spring mode is much faster than a 1 ms control step can resolve with a single
 * Euler step, so the model integrates with `substeps` internal steps per update.
 */
class SeriesElasticActuator : public ActuatorModel
{
public:
  struct Params
  {
    MotorDrive drive;
    double spring_stiffness{0.0};  ///< k [N*m/rad]
    double spring_damping{0.0};    ///< b_s [N*m*s/rad], material damping of the spring
    double motor_inertia{0.0};     ///< J [kg*m^2], rotor + gear inertia reflected to the output
    double motor_damping{0.0};     ///< b_m [N*m*s/rad], gear friction (viscous) at the output
    double torque_kp{0.0};         ///< kp_t [-], torque loop proportional gain
    double torque_ki{0.0};         ///< ki_t [1/s], torque loop integral gain
    double active_damping{0.0};    ///< d_a [N*m*s/rad], damping on the spring deflection rate
    double substeps{0.0};          ///< internal integration steps per update [-] (>= 1)
  };

  static const std::vector<std::string> & parameter_names();
  static bool params_from_map(const ParameterMap & map, Params & params, std::string & error);

  explicit SeriesElasticActuator(const Params & params);

  const char * type() const override {return "series_elastic";}
  void reset(double q, double q_dot, double joint_torque) override;
  double update(double torque_command, double q, double q_dot, double dt) override;
  double aux(int index) const override;
  const char * aux_name(int index) const override;

  double spring_torque(double q, double q_dot) const;
  double deflection(double q) const {return theta_ - q;}

private:
  Params params_;
  int substeps_{1};
  double theta_{0.0};           // [rad]
  double omega_{0.0};           // [rad/s]
  double torque_integral_{0.0};  // [N*m]
  double motor_torque_{0.0};    // [N*m], last motor torque (after limits)
  double last_deflection_{0.0};  // [rad]
};

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__SERIES_ELASTIC_ACTUATOR_HPP_
