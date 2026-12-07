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

    auto_declare<std::string>("control_location", "pc");  // pc | mcu
    auto_declare<std::string>("mcu.port", "/dev/ttyACM0");
    auto_declare<int>("mcu.baud", 115200);                // ignored by USB CDC devices
    auto_declare<double>("mcu.reply_timeout", 0.01);      // s
    auto_declare<double>("mcu.command_timeout", 0.05);    // s
    auto_declare<double>("mcu.config_timeout", 2.0);      // s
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
  if (n != kJoints) {
    RCLCPP_ERROR(logger, "Expected exactly %zu joints [shoulder, elbow], got %zu.", kJoints, n);
    return CallbackReturn::ERROR;
  }

  if (!configure_control_law()) {
    return CallbackReturn::ERROR;
  }
  if (!configure_actuators()) {
    return CallbackReturn::ERROR;
  }
  if (!configure_mcu_link()) {
    return CallbackReturn::ERROR;
  }

  // Allocate everything update() needs, here and not in the realtime loop.
  reference_.assign(n, 0.0);
  reference_velocity_.assign(n, 0.0);
  positions_.assign(n, 0.0);
  velocities_.assign(n, 0.0);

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

  if (on_mcu_) {
    // Link timing and health, one sample per control cycle (for the PC vs MCU analysis).
    pil_pub_ = node->create_publisher<PilStateMsg>("~/pil_state", rclcpp::SystemDefaultsQoS());
    rt_pil_pub_ = std::make_unique<realtime_tools::RealtimePublisher<PilStateMsg>>(pil_pub_);
    pil_msg_.layout.dim.resize(1);
    pil_msg_.layout.dim[0].label =
      "torque_age_ms,round_trip_us,mcu_compute_us,replies,timeouts,crc_errors,fault";
    pil_msg_.layout.dim[0].size = 7;
    pil_msg_.layout.dim[0].stride = 7;
    pil_msg_.data.assign(7, 0.0);
  }

  return CallbackReturn::SUCCESS;
}

// Gains (gains.<joint>.*) and gravity model (gravity_compensation.*) -> ArmControlLaw.
bool ArmPidController::configure_control_law()
{
  auto node = get_node();
  const auto logger = node->get_logger();

  for (std::size_t i = 0; i < kJoints; ++i) {
    const std::string prefix = "gains." + joint_names_[i] + ".";
    PidGains & g = gains_[i];
    g.kp = auto_declare<double>(prefix + "kp", 0.0);
    g.ki = auto_declare<double>(prefix + "ki", 0.0);
    g.kd = auto_declare<double>(prefix + "kd", 0.0);
    g.i_max = auto_declare<double>(prefix + "i_max", 0.0);
    g.u_max = auto_declare<double>(prefix + "u_max", 0.0);
    RCLCPP_INFO(
      logger, "%s: kp=%.3g ki=%.3g kd=%.3g i_max=%.3g u_max=%.3g", joint_names_[i].c_str(),
      g.kp, g.ki, g.kd, g.i_max, g.u_max);
  }
  if (!law_.set_gains(gains_)) {
    RCLCPP_ERROR(logger, "Invalid gains (all must be >= 0, u_max > 0).");
    return false;
  }

  gravity_ff_enabled_ = node->get_parameter("gravity_compensation.enabled").as_bool();
  gravity_ff_scale_ = node->get_parameter("gravity_compensation.scale").as_double();
  ArmGravityParams & p = gravity_params_;
  p.gravity = node->get_parameter("gravity_compensation.gravity").as_double();
  p.upper_arm_mass = node->get_parameter("gravity_compensation.upper_arm_mass").as_double();
  p.upper_arm_com = node->get_parameter("gravity_compensation.upper_arm_com").as_double();
  p.upper_arm_length = node->get_parameter("gravity_compensation.upper_arm_length").as_double();
  p.forearm_mass = node->get_parameter("gravity_compensation.forearm_mass").as_double();
  p.forearm_com = node->get_parameter("gravity_compensation.forearm_com").as_double();
  p.hand_mass = node->get_parameter("gravity_compensation.hand_mass").as_double();
  p.hand_com = node->get_parameter("gravity_compensation.hand_com").as_double();
  if (!gravity_ff_enabled_) {
    law_.disable_gravity_compensation();
    return true;
  }
  if (!law_.set_gravity_compensation(p, gravity_ff_scale_)) {
    RCLCPP_ERROR(logger, "Invalid gravity_compensation parameters.");
    return false;
  }
  RCLCPP_INFO(
    logger, "Gravity compensation on: a1=%.4f kg*m, a2=%.4f kg*m, scale=%.2f",
    law_.gravity_model().a1(), law_.gravity_model().a2(), gravity_ff_scale_);
  return true;
}

// control_location = mcu: open the serial port now (non-realtime); the configuration is sent
// on every activation, which also resets the MCU's integrators.
bool ArmPidController::configure_mcu_link()
{
  auto node = get_node();
  const auto logger = node->get_logger();
  const std::string location = node->get_parameter("control_location").as_string();
  if (location != "pc" && location != "mcu") {
    RCLCPP_ERROR(logger, "control_location must be 'pc' or 'mcu', got '%s'.", location.c_str());
    return false;
  }
  on_mcu_ = location == "mcu";
  pil_link_.reset();
  if (!on_mcu_) {
    RCLCPP_INFO(logger, "Control law runs on the PC.");
    return true;
  }
  mcu_port_ = node->get_parameter("mcu.port").as_string();
  mcu_baud_ = static_cast<int>(node->get_parameter("mcu.baud").as_int());
  mcu_reply_timeout_ = node->get_parameter("mcu.reply_timeout").as_double();
  mcu_command_timeout_ = node->get_parameter("mcu.command_timeout").as_double();
  mcu_config_timeout_ = node->get_parameter("mcu.config_timeout").as_double();
  if (!(mcu_reply_timeout_ > 0.0) || !(mcu_command_timeout_ > 0.0) ||
    !(mcu_config_timeout_ > 0.0))
  {
    RCLCPP_ERROR(logger, "mcu.*_timeout parameters must be > 0.");
    return false;
  }
  pil_link_ = std::make_unique<PilLink>();
  std::string error;
  if (!pil_link_->open(mcu_port_, mcu_baud_, error)) {
    RCLCPP_ERROR(logger, "MCU serial port: %s", error.c_str());
    pil_link_.reset();
    return false;
  }
  RCLCPP_INFO(logger, "Control law runs on the MCU at %s.", mcu_port_.c_str());
  return true;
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
  law_.reset();

  // Start the actuators already holding the arm against gravity (pre-loaded spring,
  // pressurised muscles, motor current), so activation does not drop the arm.
  const double q[kJoints] = {positions_[0], positions_[1]};
  double tau_gravity[kJoints];
  law_.gravity_torques(q, tau_gravity);
  for (std::size_t i = 0; i < actuators_.size(); ++i) {
    actuators_[i]->reset(positions_[i], velocities_[i], tau_gravity[i]);
  }

  if (on_mcu_) {
    // Send gains + gravity model from this controller's YAML: one source of truth, nothing
    // hard-coded in the firmware. Blocks until acknowledged (a few ms, only on activation).
    pil_link_->stop();
    std::string error;
    const auto config = pil::make_config(gains_, gravity_ff_enabled_, gravity_params_,
        gravity_ff_scale_);
    if (!pil_link_->configure(config, static_cast<int>(mcu_config_timeout_ * 1000.0), error) ||
      !pil_link_->start(static_cast<int>(mcu_reply_timeout_ * 1e6), error))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "MCU: %s", error.c_str());
      return CallbackReturn::ERROR;
    }
    pil_sample_ = PilSample();
    first_update_ = true;
    mcu_fault_ = false;
    RCLCPP_INFO(get_node()->get_logger(), "MCU configured, link running.");
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn ArmPidController::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Leave the actuators torque-free when the controller stops.
  zero_commands();
  if (pil_link_) {
    pil_link_->stop();  // the MCU resets its integrators after its State timeout
  }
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

  // 3. Control law: tau_cmd = sat(PID + gravity feedforward), on the PC or on the MCU.
  const double dt = period.seconds();
  for (std::size_t i = 0; i < kJoints; ++i) {
    law_in_.q_ref[i] = reference_[i];
    law_in_.q_dot_ref[i] = reference_velocity_[i];
    law_in_.q[i] = positions_[i];
    law_in_.q_dot[i] = velocities_[i];
  }
  law_in_.dt = dt;
  double tau_cmd[kJoints];
  if (on_mcu_) {
    exchange_with_mcu(time, tau_cmd);
  } else {
    law_.compute(law_in_, law_out_);
    tau_cmd[0] = law_out_.tau[0];
    tau_cmd[1] = law_out_.tau[1];
  }

  // 4. Actuator model -> joint torque command.
  for (std::size_t i = 0; i < kJoints; ++i) {
    const double error = reference_[i] - positions_[i];
    // e_dot = q_dot_ref - q_dot (see ArmControlLaw); recomputed here for logging, because in
    // mcu mode the law's own values stay on the MCU.
    const double error_dot = reference_velocity_[i] - velocities_[i];
    const double tau = tau_cmd[i];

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
  if (on_mcu_) {
    rt_pil_pub_->try_publish(pil_msg_);
  }

  return return_type::OK;
}

void ArmPidController::exchange_with_mcu(const rclcpp::Time & time, double (& tau)[kJoints])
{
  const double now = time.seconds();
  if (first_update_) {
    activation_time_ = now;
    first_update_ = false;
  }

  // Hand the newest measurement to the I/O thread (never blocks) ...
  PilRequest request;
  for (std::size_t i = 0; i < kJoints; ++i) {
    request.q_ref[i] = law_in_.q_ref[i];
    request.q_dot_ref[i] = law_in_.q_dot_ref[i];
    request.q[i] = law_in_.q[i];
    request.q_dot[i] = law_in_.q_dot[i];
  }
  request.time = now;
  pil_link_->submit(request);

  // ... and apply the newest torque the MCU has returned (zero-order hold). It was computed
  // from an older measurement: that delay is what processor-in-the-loop makes visible.
  pil_link_->latest(pil_sample_);  // keeps the previous sample if the slot is busy
  const bool have_torque = pil_sample_.count > 0;
  const double age = have_torque ? now - pil_sample_.state_time : now - activation_time_;
  const auto stats = pil_link_->stats();
  const bool not_configured = have_torque && (pil_sample_.flags & pil::kFlagNotConfigured);

  // Fail-safe: no fresh torque (MCU stopped, cable pulled) -> zero torque, like the PID's
  // NaN fail-safe. Not latched: the loop continues when the MCU answers again.
  mcu_fault_ = age > mcu_command_timeout_ || not_configured || stats.failed;
  if (mcu_fault_ || !have_torque) {
    tau[0] = 0.0;
    tau[1] = 0.0;
    if (mcu_fault_) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 2000,
        "MCU torque is %.1f ms old (limit %.1f ms)%s%s: commanding zero torque.", age * 1e3,
        mcu_command_timeout_ * 1e3, not_configured ? ", MCU not configured" : "",
        stats.failed ? ", serial port failed" : "");
    }
  } else {
    tau[0] = pil_sample_.tau[0];
    tau[1] = pil_sample_.tau[1];
  }

  pil_msg_.data[0] = age * 1e3;
  pil_msg_.data[1] = pil_sample_.round_trip_us;
  pil_msg_.data[2] = pil_sample_.compute_us;
  pil_msg_.data[3] = static_cast<double>(stats.replies);
  pil_msg_.data[4] = static_cast<double>(stats.timeouts);
  pil_msg_.data[5] = static_cast<double>(stats.crc_errors);
  pil_msg_.data[6] = mcu_fault_ ? 1.0 : 0.0;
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
