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

#include "arm_control/pil_device.hpp"

namespace arm_control
{
namespace pil
{

PilDevice::PilDevice(
  WriteFn write, void * context, MicrosFn micros, std::uint32_t state_timeout_us)
: write_(write), context_(context), micros_(micros), state_timeout_us_(state_timeout_us)
{
}

void PilDevice::receive(std::uint8_t byte)
{
  if (!parser_.push(byte)) {
    return;
  }
  switch (static_cast<MsgType>(parser_.type())) {
    case MsgType::kState: {
        StateMsg msg;
        if (decode(parser_.payload(), parser_.length(), msg)) {
          handle_state(msg);
        }
        break;
      }
    case MsgType::kConfig: {
        ConfigMsg msg;
        if (decode(parser_.payload(), parser_.length(), msg)) {
          handle_config(msg);
        }
        break;
      }
    case MsgType::kTorque:
    case MsgType::kConfigAck:
      break;  // PC -> MCU direction only
  }
}

void PilDevice::poll()
{
  // Unsigned subtraction handles the 32-bit micros() wrap-around (every ~71 min).
  if (active_ && static_cast<std::uint32_t>(micros_() - last_state_us_) > state_timeout_us_) {
    active_ = false;
    law_.reset();
  }
}

void PilDevice::handle_state(const StateMsg & msg)
{
  last_state_us_ = micros_();
  active_ = true;
  ++states_handled_;

  TorqueMsg reply;
  reply.seq = msg.seq;
  if (!configured_) {
    // Never move the arm with unknown gains: answer with zero torque and a flag.
    reply.flags = kFlagNotConfigured;
  } else {
    for (std::size_t i = 0; i < kJoints; ++i) {
      input_.q_ref[i] = msg.q_ref[i];
      input_.q_dot_ref[i] = msg.q_dot_ref[i];
      input_.q[i] = msg.q[i];
      input_.q_dot[i] = msg.q_dot[i];
    }
    input_.dt = msg.dt;

    // Measure only the control law: this is the number to compare with the PC.
    const std::uint32_t t0 = micros_();
    law_.compute(input_, output_);
    const std::uint32_t elapsed = micros_() - t0;
    reply.compute_us = static_cast<std::uint16_t>(elapsed > 0xFFFFU ? 0xFFFFU : elapsed);

    for (std::size_t i = 0; i < kJoints; ++i) {
      reply.tau[i] = static_cast<float>(output_.tau[i]);
    }
    reply.flags = static_cast<std::uint8_t>(
      (output_.saturated[0] ? kFlagSaturatedShoulder : 0U) |
      (output_.saturated[1] ? kFlagSaturatedElbow : 0U));
  }
  send(tx_, encode(reply, tx_, sizeof(tx_)));
}

void PilDevice::handle_config(const ConfigMsg & msg)
{
  PidGains gains[kJoints];
  ArmGravityParams gravity;
  read_config(msg, gains, gravity);

  ConfigAckMsg ack;
  const bool gains_ok = law_.set_gains(gains);
  bool gravity_ok = true;
  if (msg.gravity_enabled != 0U) {
    gravity_ok = law_.set_gravity_compensation(gravity, msg.gravity_scale);
  } else {
    law_.disable_gravity_compensation();
  }
  if (!gains_ok) {
    ack.status = kConfigInvalidGains;
  } else if (!gravity_ok) {
    ack.status = kConfigInvalidGravity;
  } else {
    ack.status = kConfigOk;
  }
  configured_ = ack.status == kConfigOk;
  law_.reset();
  send(tx_, encode(ack, tx_, sizeof(tx_)));
}

void PilDevice::send(const std::uint8_t * frame, std::size_t length)
{
  if (length > 0 && write_ != nullptr) {
    write_(context_, frame, length);
  }
}

}  // namespace pil
}  // namespace arm_control
