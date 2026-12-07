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

#include "arm_control/arm_pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "actuator_models/factory.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace arm_control
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using controller_interface::return_type;

// ---------------------------------------------------------------------------
// Lifecycle: on_init -> on_configure -> on_activate <-> on_deactivate
// on_init/on_configure run outside the realtime loop, so they may allocate and
// talk to the parameter server; update() must not.
// ---------------------------------------------------------------------------

CallbackReturn ArmPidController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", std::vector<std::string>{});
    auto_declare<std::string>("actuator_model", "ideal");

    auto_declare<bool>("gravity_compensation.enabled", true);
    auto_declare<double>("gravity_compensation.scale", 1.0);
    auto_declare<double>("gravity_compensation.gravity", 9.81);
    auto_declare<double>("gravity_compensation.upper_arm_mass", 0.0);
    auto_declare<double>("gravity_compensation.upper_arm_com", 0.0);
    auto_declare<double>("gravity_compensation.upper_arm_length", 0.0);
    auto_declare<double>("gravity_compensation.forearm_mass", 0.0);
    auto_declare<double>("gravity_compensation.forearm_com", 0.0);
    auto_declare<double>("gravity_compensation.hand_mass", 0.0);
    auto_declare<double>("gravity_compensation.hand_com", 0.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception in on_init: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmPidController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  const auto logger = node->get_logger();

  joint_names_ = node->get_parameter("joints").as_string_array();
  if (joint_names_.empty()) {
    RCLCPP_ERROR(logger, "Parameter 'joints' is empty.");
    return CallbackReturn::ERROR;
  }
  const std::size_t n = joint_names_.size();

  // Per-joint gains: gains.<joint>.{kp, ki, kd, i_max, u_max}
  pids_.assign(n, Pid());
  for (std::size_t i = 0; i < n; ++i) {
    const std::string prefix = "gains." + joint_names_[i] + ".";
    PidGains g;
    g.kp = auto_declare<double>(prefix + "kp", 0.0);
    g.ki = auto_declare<double>(prefix + "ki", 0.0);
    g.kd = auto_declare<double>(prefix + "kd", 0.0);
    g.i_max = auto_declare<double>(prefix + "i_max", 0.0);
    g.u_max = auto_declare<double>(prefix + "u_max", 0.0);
    if (!pids_[i].set_gains(g)) {
      RCLCPP_ERROR(
        logger, "Invalid gains for joint '%s' (all must be >= 0, u_max > 0).",
        joint_names_[i].c_str());
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(
      logger, "%s: kp=%.3g ki=%.3g kd=%.3g i_max=%.3g u_max=%.3g", joint_names_[i].c_str(),
      g.kp, g.ki, g.kd, g.i_max, g.u_max);
  }

  gravity_ff_enabled_ = node->get_parameter("gravity_compensation.enabled").as_bool();
  gravity_ff_scale_ = node->get_parameter("gravity_compensation.scale").as_double();
  if (gravity_ff_enabled_) {
    if (n != 2) {
      RCLCPP_ERROR(logger, "Gravity compensation needs exactly 2 joints [shoulder, elbow].");
      return CallbackReturn::ERROR;
    }
    ArmGravityParams p;
    p.gravity = node->get_parameter("gravity_compensation.gravity").as_double();
    p.upper_arm_mass = node->get_parameter("gravity_compensation.upper_arm_mass").as_double();
    p.upper_arm_com = node->get_parameter("gravity_compensation.upper_arm_com").as_double();
    p.upper_arm_length = node->get_parameter("gravity_compensation.upper_arm_length").as_double();
    p.forearm_mass = node->get_parameter("gravity_compensation.forearm_mass").as_double();
    p.forearm_com = node->get_parameter("gravity_compensation.forearm_com").as_double();
    p.hand_mass = node->get_parameter("gravity_compensation.hand_mass").as_double();
    p.hand_com = node->get_parameter("gravity_compensation.hand_com").as_double();
    if (!gravity_model_.set_params(p) || !std::isfinite(gravity_ff_scale_)) {
      RCLCPP_ERROR(logger, "Invalid gravity_compensation parameters.");
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(
      logger, "Gravity compensation on: a1=%.4f kg*m, a2=%.4f kg*m, scale=%.2f",
      gravity_model_.a1(), gravity_model_.a2(), gravity_ff_scale_);
  }

  if (!configure_actuators()) {
    return CallbackReturn::ERROR;
  }

  // Allocate everything update() needs, here and not in the realtime loop.
  reference_.assign(n, 0.0);
  reference_velocity_.assign(n, 0.0);
  positions_.assign(n, 0.0);
  velocities_.assign(n, 0.0);
  gravity_torques_.assign(n, 0.0);

  reference_sub_ = node->create_subscription<ReferenceMsg>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const std::shared_ptr<ReferenceMsg> msg) {reference_buffer_.writeFromNonRT(msg);});

  state_pub_ = node->create_publisher<StateMsg>("~/controller_state", rclcpp::SystemDefaultsQoS());
  rt_state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<StateMsg>>(state_pub_);
  state_msg_.dof_states.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    state_msg_.dof_states[i].name = joint_names_[i];
  }

  // Actuator state: one row per joint [tau_cmd, tau_joint, aux0, aux1].
  actuator_pub_ = node->create_publisher<ActuatorStateMsg>(
    "~/actuator_state", rclcpp::SystemDefaultsQoS());
  rt_actuator_pub_ =
    std::make_unique<realtime_tools::RealtimePublisher<ActuatorStateMsg>>(actuator_pub_);
  actuator_msg_.data.assign(n * kActuatorFields, 0.0);
  actuator_msg_.layout.dim.resize(2);
  actuator_msg_.layout.dim[0].label = "joints";
  actuator_msg_.layout.dim[0].size = static_cast<uint32_t>(n);
  actuator_msg_.layout.dim[0].stride = static_cast<uint32_t>(n * kActuatorFields);
  actuator_msg_.layout.dim[1].label = std::string("tau_cmd_Nm,tau_joint_Nm,") +
    actuators_[0]->aux_name(0) + "," + actuators_[0]->aux_name(1);
  actuator_msg_.layout.dim[1].size = static_cast<uint32_t>(kActuatorFields);
  actuator_msg_.layout.dim[1].stride = static_cast<uint32_t>(kActuatorFields);

  return CallbackReturn::SUCCESS;
}

// Parameters: actuator_model: <type>, and per joint actuators.<type>.<joint>.<name>.
// All joints use the same model type, each with its own parameters.
bool ArmPidController::configure_actuators()
{
  auto node = get_node();
  const auto logger = node->get_logger();
  actuator_type_ = node->get_parameter("actuator_model").as_string();

  std::vector<std::string> names;
  if (!actuator_models::parameter_names(actuator_type_, names)) {
    RCLCPP_ERROR(logger, "Unknown actuator_model '%s'.", actuator_type_.c_str());
    return false;
  }

  actuators_.clear();
  for (const auto & joint : joint_names_) {
    const std::string prefix = "actuators." + actuator_type_ + "." + joint + ".";
    actuator_models::ParameterMap params;
    for (const auto & name : names) {
      // NaN default marks a parameter that is missing from the YAML.
      const double value = auto_declare<double>(prefix + name,
          std::numeric_limits<double>::quiet_NaN());
      if (!std::isnan(value)) {
        params[name] = value;
      }
    }
    std::string error;
    std::unique_ptr<actuator_models::ActuatorModel> model;
    try {
      model = actuator_models::create(actuator_type_, params, error);
    } catch (const std::exception & e) {
      error = e.what();
    }
    if (!model) {
      RCLCPP_ERROR(logger, "Actuator for '%s': %s (prefix %s)", joint.c_str(), error.c_str(),
        prefix.c_str());
      return false;
    }
    actuators_.push_back(std::move(model));
  }
  RCLCPP_INFO(logger, "Actuator model: %s", actuator_type_.c_str());
  return true;
}

// Tell the controller_manager which interfaces we claim. Claiming is exclusive for
// command interfaces: no other active controller may write to these joints.
InterfaceConfiguration ArmPidController::command_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

// state_interfaces_ is filled in exactly this order: [q0, qd0, q1, qd1, ...].
InterfaceConfiguration ArmPidController::state_interface_configuration() const
{
  InterfaceConfiguration config{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & joint : joint_names_) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return config;
}

CallbackReturn ArmPidController::on_activate(const rclcpp_lifecycle::State &)
{
  // Bumpless start: hold the current position instead of jumping to an old reference.
  if (!read_joint_states(positions_, velocities_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not read joint states on activation.");
    return CallbackReturn::ERROR;
  }
  reference_ = positions_;
  std::fill(reference_velocity_.begin(), reference_velocity_.end(), 0.0);
  reference_buffer_.writeFromNonRT(std::shared_ptr<ReferenceMsg>());  // drop stale messages
  for (auto & pid : pids_) {
    pid.reset();
  }

  // Start the actuators already holding the arm against gravity (pre-loaded spring,
  // pressurised muscles, motor current), so activation does not drop the arm.
  std::fill(gravity_torques_.begin(), gravity_torques_.end(), 0.0);
  if (gravity_ff_enabled_) {
    gravity_model_.torques(positions_[0], positions_[1], gravity_torques_[0], gravity_torques_[1]);
    gravity_torques_[0] *= gravity_ff_scale_;
    gravity_torques_[1] *= gravity_ff_scale_;
  }
  for (std::size_t i = 0; i < actuators_.size(); ++i) {
    actuators_[i]->reset(positions_[i], velocities_[i], gravity_torques_[i]);
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmPidController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Leave the actuators torque-free when the controller stops.
  zero_commands();
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
// Realtime loop (runs at controller_manager.update_rate, here 1 kHz).
// No allocation, no blocking calls, no exceptions.
// ---------------------------------------------------------------------------

return_type ArmPidController::update(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const std::size_t n = joint_names_.size();

  // 1. Take over a new reference if one arrived and it is valid.
  //    n values: positions (velocity reference 0, e.g. steps);
  //    2n values: positions followed by velocities (trajectories).
  const auto * new_ref = reference_buffer_.readFromRT();
  if (new_ref && *new_ref) {
    const auto & data = (*new_ref)->data;
    if (data.size() == n || data.size() == 2 * n) {
      const bool has_velocity = data.size() == 2 * n;
      for (std::size_t i = 0; i < n; ++i) {
        const double v = has_velocity ? data[n + i] : 0.0;
        if (std::isfinite(data[i]) && std::isfinite(v)) {
          reference_[i] = data[i];
          reference_velocity_[i] = v;
        }
      }
    } else {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "Reference has %zu values, expected %zu or %zu; ignored.", data.size(), n, 2 * n);
    }
  }

  // 2. Read the measurements.
  if (!read_joint_states(positions_, velocities_)) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 2000, "Failed to read joint states.");
    zero_commands();
    return return_type::ERROR;
  }

  // 3. Gravity feedforward from the *measured* configuration.
  if (gravity_ff_enabled_) {
    gravity_model_.torques(positions_[0], positions_[1], gravity_torques_[0], gravity_torques_[1]);
    gravity_torques_[0] *= gravity_ff_scale_;
    gravity_torques_[1] *= gravity_ff_scale_;
  }

  // 4. PID per joint -> actuator model -> joint torque command.
  const double dt = period.seconds();
  for (std::size_t i = 0; i < n; ++i) {
    const double error = reference_[i] - positions_[i];
    // e_dot = q_dot_ref - q_dot. Both velocities are given (reference) or measured, so
    // nothing is differentiated numerically and a position step causes no derivative kick.
    // Without a velocity reference (steps) this is -q_dot.
    const double error_dot = reference_velocity_[i] - velocities_[i];
    const double tau = pids_[i].update(error, error_dot, dt, gravity_torques_[i]);

    // The physical actuator decides what torque actually reaches the joint.
    const double tau_joint = actuators_[i]->update(tau, positions_[i], velocities_[i], dt);
    if (!command_interfaces_[i].set_value(tau_joint)) {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "Could not set effort command for %s.", joint_names_[i].c_str());
    }

    auto & s = state_msg_.dof_states[i];
    s.reference = reference_[i];
    s.feedback = positions_[i];
    s.feedback_dot = velocities_[i];
    s.error = error;
    s.error_dot = error_dot;
    s.time_step = dt;
    s.output = tau;

    double * row = &actuator_msg_.data[i * kActuatorFields];
    row[0] = tau;
    row[1] = tau_joint;
    row[2] = actuators_[i]->aux(0);
    row[3] = actuators_[i]->aux(1);
  }

  // 5. Publish controller and actuator state for logging (skipped if a publisher is busy).
  state_msg_.header.stamp = time;
  rt_state_pub_->try_publish(state_msg_);
  rt_actuator_pub_->try_publish(actuator_msg_);

  return return_type::OK;
}

bool ArmPidController::read_joint_states(
  std::vector<double> & positions, std::vector<double> & velocities)
{
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto q = state_interfaces_[2 * i].get_optional();
    const auto qd = state_interfaces_[2 * i + 1].get_optional();
    if (!q || !qd) {
      return false;
    }
    positions[i] = *q;
    velocities[i] = *qd;
  }
  return true;
}

bool ArmPidController::zero_commands()
{
  bool ok = true;
  for (auto & command : command_interfaces_) {
    ok = command.set_value(0.0) && ok;
  }
  return ok;
}

}  // namespace arm_control

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(arm_control::ArmPidController, controller_interface::ControllerInterface)
