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

#ifndef ARM_CONTROL__ARM_GRAVITY_MODEL_HPP_
#define ARM_CONTROL__ARM_GRAVITY_MODEL_HPP_

namespace arm_control
{

/// Mass properties of the planar 2-link arm. Must match arm_description/urdf/arm_properties.xacro.
struct ArmGravityParams
{
  double gravity{9.81};          ///< [m/s^2]
  double upper_arm_mass{0.0};    ///< [kg]
  double upper_arm_com{0.0};     ///< shoulder axis -> upper arm centre of mass [m]
  double upper_arm_length{0.0};  ///< shoulder axis -> elbow axis [m]
  double forearm_mass{0.0};      ///< [kg]
  double forearm_com{0.0};       ///< elbow axis -> forearm centre of mass [m]
  double hand_mass{0.0};         ///< [kg]
  double hand_com{0.0};          ///< elbow axis -> hand centre of mass [m]
};

/**
 * Gravity torques of the 2-link arm (shoulder pitch q1, elbow q2), q = 0 hanging down,
 * positive angles lifting the arm forward.
 *
 * Potential energy:  V(q) = -g * (a1*cos(q1) + a2*cos(q1 + q2))
 * Gravity torque the actuators must supply to hold the arm, tau = dV/dq:
 *   tau_shoulder = g * (a1*sin(q1) + a2*sin(q1 + q2))
 *   tau_elbow    = g *  a2*sin(q1 + q2)
 * with the "first moments of mass"
 *   a1 = m_upper*c_upper + (m_forearm + m_hand)*l_upper   [kg*m]
 *   a2 = m_forearm*c_forearm + m_hand*c_hand              [kg*m]
 */
class ArmGravityModel
{
public:
  ArmGravityModel() = default;
  explicit ArmGravityModel(const ArmGravityParams & params);

  /// Returns false and keeps the old parameters if any value is negative or not finite.
  bool set_params(const ArmGravityParams & params);

  /// Holding torques [N*m] for joint angles [rad].
  void torques(double q_shoulder, double q_elbow, double & tau_shoulder, double & tau_elbow) const;

  double a1() const {return a1_;}
  double a2() const {return a2_;}
  double gravity() const {return gravity_;}

private:
  double gravity_{0.0};
  double a1_{0.0};
  double a2_{0.0};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__ARM_GRAVITY_MODEL_HPP_
