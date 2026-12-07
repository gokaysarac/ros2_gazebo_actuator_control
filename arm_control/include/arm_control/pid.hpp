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

#ifndef ARM_CONTROL__PID_HPP_
#define ARM_CONTROL__PID_HPP_

// Deliberately free of ROS and of dynamic memory / exceptions, so the same class
// can be compiled for the OpenRB-150 microcontroller (processor-in-the-loop, Phase 6).

namespace arm_control
{

/// PID gains and limits for one joint. Units assume a position loop producing torque.
struct PidGains
{
  double kp{0.0};     ///< Proportional gain [N*m/rad]
  double ki{0.0};     ///< Integral gain [N*m/(rad*s)]
  double kd{0.0};     ///< Derivative gain [N*m*s/rad]
  double i_max{0.0};  ///< Limit of the integral term |I| [N*m]
  double u_max{0.0};  ///< Output (torque) limit |u| [N*m], i.e. the actuator limit
};

/// True if all gains are finite and non-negative and u_max > 0.
bool gains_valid(const PidGains & gains);

/**
 * PID controller with output saturation and anti-windup.
 *
 *   u = sat( kp*e + I + kd*e_dot + u_ff ),   I = integral of ki*e dt, |I| <= i_max
 *
 * - The caller passes the error derivative e_dot. For a position loop with a constant
 *   reference this is simply -velocity, which is measured directly, so no numerical
 *   differentiation (and no derivative kick on reference steps) is needed.
 * - The integral term stores ki*integral(e) (not integral(e)), so changing ki at runtime
 *   does not cause a jump in the output ("bumpless" gain change).
 * - Anti-windup by conditional integration (clamping): the integral is not updated
 *   in a step where the output is saturated and integrating would push it further
 *   into saturation.
 * - u_ff is a feedforward torque (e.g. gravity compensation). It is added before the
 *   saturation, so the total torque never exceeds the actuator limit.
 */
class Pid
{
public:
  Pid() = default;
  explicit Pid(const PidGains & gains);

  /// Set new gains. Returns false and keeps the old gains if they are invalid.
  bool set_gains(const PidGains & gains);
  const PidGains & gains() const {return gains_;}

  /// Clear the integral term and the stored output.
  void reset();

  /**
   * Compute one control step.
   * @param error       reference - measurement [rad]
   * @param error_dot   time derivative of the error [rad/s]
   * @param dt          time since the last call [s]; if dt <= 0 the integral is not updated
   * @param feedforward torque added before saturation [N*m]
   * @return saturated output torque [N*m]; 0 if any input is NaN/inf (fail-safe)
   */
  double update(double error, double error_dot, double dt, double feedforward = 0.0);

  double integral_term() const {return i_term_;}
  double last_output() const {return output_;}
  bool saturated() const {return saturated_;}

private:
  PidGains gains_{};
  double i_term_{0.0};
  double output_{0.0};
  bool saturated_{false};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__PID_HPP_
