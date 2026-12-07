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

#ifndef ARM_CONTROL__ARM_PID_CONTROLLER_HPP_
#define ARM_CONTROL__ARM_PID_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "actuator_models/actuator_model.hpp"
#include "arm_control/arm_control_law.hpp"
#include "arm_control/pil_link.hpp"
#include "control_msgs/msg/multi_dof_state_stamped.hpp"
#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace arm_control
{

/**
 * Joint-space PID position controller writing joint torque (effort interface).
 *
 * Per joint i:  tau_cmd_i   = sat( PID(q_ref_i - q_i, q_dot_ref_i - q_dot_i) + tau_gravity_i )
 *               tau_joint_i = ActuatorModel_i(tau_cmd_i, q_i, q_dot_i)   -> effort interface
 *
 * The actuator model (parameter `actuator_model`: ideal, dc_gearmotor, series_elastic,
 * pneumatic_muscle) represents the physical actuator between the controller and the joint.
 *
 * Where tau_cmd is computed (parameter `control_location`):
 *   pc:  here, in update()
 *   mcu: on a microcontroller over USB serial (processor-in-the-loop, see PilLink). The MCU
 *        runs the same ArmControlLaw class; this controller sends it the measurements and
 *        applies the newest torque it returned. The actuator model stays on the PC: it is
 *        part of the simulated plant, not of the controller.
 *
 * Interfaces
 *   command: <joint>/effort
 *   state:   <joint>/position, <joint>/velocity
 * Topics
 *   ~/reference       (std_msgs/Float64MultiArray)  in `joints` order: n positions [rad],
 *                      or n positions followed by n velocities [rad/s] (trajectory following)
 *   ~/controller_state (control_msgs/MultiDOFStateStamped)  reference, feedback, error,
 *                      output (= tau_cmd, the controller's torque request)
 *   ~/actuator_state  (std_msgs/Float64MultiArray)  per joint [tau_cmd, tau_joint, aux0, aux1];
 *                      aux names are in layout.dim[1].label
 *   ~/pil_state       (std_msgs/Float64MultiArray)  mcu mode only: link timing and health,
 *                      field names in layout.dim[0].label
 *
 * Exactly two joints in the order [shoulder, elbow] (the 2-DOF arm's control law).
 */
class ArmPidController : public controller_interface::ControllerInterface
{
public:
  ArmPidController() = default;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using ReferenceMsg = std_msgs::msg::Float64MultiArray;
  using StateMsg = control_msgs::msg::MultiDOFStateStamped;

  using ActuatorStateMsg = std_msgs::msg::Float64MultiArray;
  using PilStateMsg = std_msgs::msg::Float64MultiArray;
  static constexpr std::size_t kActuatorFields = 2 + actuator_models::ActuatorModel::kNumAux;
  static constexpr std::size_t kJoints = ArmControlLaw::kJoints;

  bool read_joint_states(std::vector<double> & positions, std::vector<double> & velocities);
  bool zero_commands();
  bool configure_control_law();
  bool configure_actuators();
  bool configure_mcu_link();
  /// mcu mode: send the state, return the newest MCU torque (or zero after a timeout).
  void exchange_with_mcu(const rclcpp::Time & time, double (& tau)[kJoints]);

  std::vector<std::string> joint_names_;

  // The control law, identical on PC and MCU. On the PC it is also used in mcu mode for the
  // gravity pre-load of the actuators on activation.
  ArmControlLaw law_;
  ArmControlLaw::Input law_in_;
  ArmControlLaw::Output law_out_;
  PidGains gains_[kJoints];
  ArmGravityParams gravity_params_;
  bool gravity_ff_enabled_{false};
  double gravity_ff_scale_{1.0};  // 0..1, lets experiments compare with/without compensation

  std::string actuator_type_;
  std::vector<std::unique_ptr<actuator_models::ActuatorModel>> actuators_;

  // Processor-in-the-loop (control_location = mcu)
  bool on_mcu_{false};
  std::unique_ptr<PilLink> pil_link_;
  std::string mcu_port_;
  int mcu_baud_{115200};
  double mcu_reply_timeout_{0.0};    // [s] give up waiting for one reply
  double mcu_command_timeout_{0.0};  // [s] newest torque older than this -> zero torque
  double mcu_config_timeout_{0.0};   // [s] wait for the configuration acknowledgement
  bool first_update_{true};
  double activation_time_{0.0};      // [s] simulation time of the first update
  PilSample pil_sample_;
  bool mcu_fault_{false};

  // References arrive in a non-realtime subscriber thread and are handed to the
  // realtime update() loop through a lock-free buffer.
  rclcpp::Subscription<ReferenceMsg>::SharedPtr reference_sub_;
  realtime_tools::RealtimeBuffer<std::shared_ptr<ReferenceMsg>> reference_buffer_;
  std::vector<double> reference_;           // [rad]
  std::vector<double> reference_velocity_;  // [rad/s], 0 for position-only references

  // Preallocated buffers: no memory allocation inside update().
  std::vector<double> positions_;
  std::vector<double> velocities_;

  rclcpp::Publisher<StateMsg>::SharedPtr state_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<StateMsg>> rt_state_pub_;
  StateMsg state_msg_;

  rclcpp::Publisher<ActuatorStateMsg>::SharedPtr actuator_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<ActuatorStateMsg>> rt_actuator_pub_;
  ActuatorStateMsg actuator_msg_;

  rclcpp::Publisher<PilStateMsg>::SharedPtr pil_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<PilStateMsg>> rt_pil_pub_;
  PilStateMsg pil_msg_;
};

}  // namespace arm_control

#endif  // ARM_CONTROL__ARM_PID_CONTROLLER_HPP_
