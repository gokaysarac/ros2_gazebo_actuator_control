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

#ifndef ARM_CONTROL__ARM_CONTROL_LAW_HPP_
#define ARM_CONTROL__ARM_CONTROL_LAW_HPP_

#include <cstddef>

#include "arm_control/arm_gravity_model.hpp"
#include "arm_control/pid.hpp"

namespace arm_control
{

/**
 * The complete joint-space control law of the 2-DOF arm, without ROS:
 *
 *   tau_i = sat( PID_i(q_ref_i - q_i, q_dot_ref_i - q_dot_i) + s * tau_gravity_i(q) )
 *
 * This is the part that runs either on the PC (inside ArmPidController) or on the
 * microcontroller (processor-in-the-loop). Both use exactly this class, so a difference in
 * the results comes from the execution platform (timing, float precision), not the code.
 *
 * Deliberately microcontroller-friendly: fixed size (2 joints), no heap, no STL, no
 * exceptions; only <cmath> through the PID and gravity model.
 */
class ArmControlLaw
{
public:
  static constexpr std::size_t kJoints = 2;  ///< [shoulder, elbow]

  struct Input
  {
    double q_ref[kJoints]{};      ///< [rad]
    double q_dot_ref[kJoints]{};  ///< [rad/s]
    double q[kJoints]{};          ///< measured [rad]
    double q_dot[kJoints]{};      ///< measured [rad/s]
    double dt{0.0};               ///< time since the previous step [s]
  };

  struct Output
  {
    double tau[kJoints]{};          ///< torque command, saturated [N*m]
    double error[kJoints]{};        ///< q_ref - q [rad]
    double error_dot[kJoints]{};    ///< q_dot_ref - q_dot [rad/s]
    double tau_gravity[kJoints]{};  ///< feedforward part [N*m]
    bool saturated[kJoints]{};
  };

  ArmControlLaw() = default;

  /// Returns false (and keeps the old configuration) if a gain set is invalid.
  bool set_gains(const PidGains (& gains)[kJoints]);

  /// Enable gravity feedforward with the given model and scale (0..1).
  /// Returns false (and disables it) for invalid parameters.
  bool set_gravity_compensation(const ArmGravityParams & params, double scale);
  void disable_gravity_compensation() {gravity_enabled_ = false;}

  /// Clear the integrators (e.g. on (re)activation).
  void reset();

  /// One control step. NaN/inf inputs give zero torque (fail-safe of the PID).
  void compute(const Input & in, Output & out);

  /// Gravity feedforward at q (0 if disabled); used to pre-load actuators on activation.
  void gravity_torques(const double (& q)[kJoints], double (& tau)[kJoints]) const;

  const Pid & pid(std::size_t joint) const {return pids_[joint];}
  bool gravity_enabled() const {return gravity_enabled_;}
  const ArmGravityModel & gravity_model() const {return gravity_model_;}
  double gravity_scale() const {return gravity_scale_;}

private:
  Pid pids_[kJoints];
  ArmGravityModel gravity_model_;
  bool gravity_enabled_{false};
  double gravity_scale_{1.0};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__ARM_CONTROL_LAW_HPP_
