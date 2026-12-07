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

#ifndef ACTUATOR_MODELS__ACTUATOR_MODEL_HPP_
#define ACTUATOR_MODELS__ACTUATOR_MODEL_HPP_

#include <map>
#include <string>
#include <vector>

namespace actuator_models
{

/// Named model parameters (SI units), e.g. loaded from ROS parameters.
using ParameterMap = std::map<std::string, double>;

/**
 * Common interface of all actuator models.
 *
 * The joint controller computes a *desired* joint torque. A real actuator cannot produce it
 * instantly or exactly: it has its own low-level control loop (motor current, spring torque,
 * muscle pressure), dynamics, limits and friction. An ActuatorModel turns the desired torque
 * into the torque that actually reaches the joint, which is then applied in the simulation.
 *
 *   controller --tau_cmd--> ActuatorModel --tau_joint--> Gazebo joint
 *                               ^      (q, q_dot)            |
 *                               +----------------------------+
 *
 * update() is called once per control cycle and must be realtime-safe (no allocation).
 */
class ActuatorModel
{
public:
  /// Number of model-specific internal signals exposed for logging.
  static constexpr int kNumAux = 2;

  virtual ~ActuatorModel() = default;

  /// Model type name, e.g. "dc_gearmotor".
  virtual const char * type() const = 0;

  /**
   * Initialise the internal state so that the actuator already delivers `joint_torque`
   * at the joint state (q, q_dot). Used for a bumpless start (e.g. holding the arm
   * against gravity when the controller is activated).
   */
  virtual void reset(double q, double q_dot, double joint_torque) = 0;

  /**
   * Advance the model by dt.
   * @param torque_command desired joint torque from the controller [N*m]
   * @param q              joint position [rad]
   * @param q_dot          joint velocity [rad/s]
   * @param dt             time step [s]
   * @return torque applied to the joint [N*m]
   */
  virtual double update(double torque_command, double q, double q_dot, double dt) = 0;

  /// Internal signal i (0 <= i < kNumAux) for logging, e.g. motor current or pressure.
  virtual double aux(int index) const = 0;
  /// Name and unit of internal signal i, e.g. "current_A".
  virtual const char * aux_name(int index) const = 0;
};

/// Read every name in `names` from `map` into the matching pointer in `targets`.
/// Returns false and lists the missing names in `error` if any is absent.
bool read_parameters(
  const ParameterMap & map, const std::vector<std::string> & names,
  const std::vector<double *> & targets, std::string & error);

/// Electrical limits of a current-controlled DC motor behind a gearbox, seen at the joint.
struct MotorDrive
{
  double torque_constant{0.0};     ///< kt [N*m/A] (= back-EMF constant ke [V*s/rad] in SI)
  double gear_ratio{0.0};          ///< N [-], motor speed = N * joint speed
  double gear_efficiency{0.0};     ///< eta [-], 0..1
  double winding_resistance{0.0};  ///< R [Ohm]
  double supply_voltage{0.0};      ///< V [V]
  double current_limit{0.0};       ///< i_max [A], driver / thermal limit

  /// Joint torque per ampere [N*m/A].
  double torque_per_amp() const {return torque_constant * gear_ratio * gear_efficiency;}

  /**
   * Current range the driver can actually push through the winding at joint speed q_dot.
   * Voltage equation: v = R*i + ke*w_motor with |v| <= V, so
   *   i in [(-V - ke*w)/R, (V - ke*w)/R], additionally |i| <= i_max.
   * At high speed the back-EMF eats the supply voltage: less torque in the direction of
   * motion (the motor's torque-speed curve), but more braking torque against it.
   */
  void current_bounds(double q_dot, double & i_low, double & i_high) const;

  bool valid() const;
};

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__ACTUATOR_MODEL_HPP_
