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

#ifndef ACTUATOR_MODELS__PNEUMATIC_MUSCLE_PAIR_HPP_
#define ACTUATOR_MODELS__PNEUMATIC_MUSCLE_PAIR_HPP_

#include <string>
#include <vector>

#include "actuator_models/actuator_model.hpp"

namespace actuator_models
{

/**
 * Antagonistic pair of pneumatic artificial muscles (McKibben type) on a pulley.
 *
 * Muscle force, static model of Chou & Hannaford (1996) with Tondu's correction factor k:
 *   F(P, eps) = P * pi*r0^2 * ( a*(1 - k*eps)^2 - b ),   F >= 0 (a muscle can only pull)
 *   a = 3 / tan^2(alpha0),   b = 1 / sin^2(alpha0)
 * r0 = rest radius, alpha0 = rest braid angle, eps = contraction ratio (L0 - L)/L0.
 * Force is largest when stretched (eps small) and drops to zero at the maximum contraction
 * eps_max = (1 - sqrt(b/a)) / k (about 30 %).
 *
 * Geometry: the flexor contracts when the joint angle increases.
 *   eps_f = eps0 + r*q/L0,  eps_e = eps0 - r*q/L0,  tau = r*(F_f - F_e) - b_j*q_dot
 *
 * Pressure control (inside the actuator, valves):
 *   - Desired torque is turned into two pressures by inverting the static model at the
 *     current angle, around a co-contraction pressure P0:
 *       P_f = P0 + dP, P_e = P0 - dP  with  r*(c_f*P_f - c_e*P_e) = tau_cmd,  c = F/P
 *     If a pressure leaves [0, P_max], it is fixed at the bound and the other one is solved.
 *     Higher P0 = stiffer joint at the same torque (both muscles pull harder).
 *   - Valves + volume: first-order pressure lag dP/dt = (P_ref - P)/T_p (tens of ms, which is
 *     the main bandwidth limit of pneumatic muscles).
 *
 * Not modelled: hysteresis of the braid, flow saturation of the valves, temperature.
 */
class PneumaticMusclePair : public ActuatorModel
{
public:
  struct Params
  {
    double muscle_radius{0.0};           ///< r0 [m], rest inner radius
    double braid_angle{0.0};             ///< alpha0 [rad], rest braid angle
    double contraction_factor{0.0};      ///< k [-], Tondu correction (>= 1)
    double rest_length{0.0};             ///< L0 [m]
    double initial_contraction{0.0};     ///< eps0 [-], contraction of both muscles at q = 0
    double pulley_radius{0.0};           ///< r [m]
    double max_pressure{0.0};            ///< P_max [Pa], gauge
    double cocontraction_pressure{0.0};  ///< P0 [Pa], sets joint stiffness
    double pressure_time_constant{0.0};  ///< T_p [s]
    double joint_damping{0.0};           ///< b_j [N*m*s/rad], braid friction seen at the joint
  };

  static const std::vector<std::string> & parameter_names();
  static bool params_from_map(const ParameterMap & map, Params & params, std::string & error);

  explicit PneumaticMusclePair(const Params & params);

  const char * type() const override {return "pneumatic_muscle";}
  void reset(double q, double q_dot, double joint_torque) override;
  double update(double torque_command, double q, double q_dot, double dt) override;
  double aux(int index) const override;
  const char * aux_name(int index) const override;

  /// Force per pressure c(eps) = pi*r0^2*(a*(1-k*eps)^2 - b), floored at 0 [m^2].
  double force_per_pressure(double contraction) const;
  /// Muscle force [N] at pressure [Pa] and contraction [-].
  double muscle_force(double pressure, double contraction) const;
  /// Contraction at which the force reaches zero.
  double max_contraction() const;
  /// Static joint torque [N*m] for given pressures at angle q (no damping).
  double static_torque(double q, double p_flexor, double p_extensor) const;
  /// Pressure references [Pa] that produce torque_command at q (see class comment).
  void allocate_pressures(
    double torque_command, double q, double & p_flexor, double & p_extensor) const;

  double flexor_pressure() const {return p_flexor_;}
  double extensor_pressure() const {return p_extensor_;}

private:
  Params params_;
  double a_{0.0};
  double b_{0.0};
  double p_flexor_{0.0};    // [Pa]
  double p_extensor_{0.0};  // [Pa]
};

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__PNEUMATIC_MUSCLE_PAIR_HPP_
