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

#ifndef ARM_CONTROL__PIL_DEVICE_HPP_
#define ARM_CONTROL__PIL_DEVICE_HPP_

#include <cstddef>
#include <cstdint>

#include "arm_control/arm_control_law.hpp"
#include "arm_control/pil_protocol.hpp"

namespace arm_control
{
namespace pil
{

/**
 * Microcontroller side of processor-in-the-loop control.
 *
 * Receives bytes, and for every valid State frame runs ArmControlLaw once and answers with
 * a Torque frame. A Config frame (sent by the PC on activation, from the same YAML as the
 * PC controller) sets gains and gravity model and resets the integrators.
 *
 * Hardware-independent: the firmware (OpenRB-150) and the PC test tool `virtual_mcu` both
 * run this class; they only differ in how bytes are written and how time is read.
 * Function pointers instead of std::function: no heap and no RTTI on the MCU.
 */
class PilDevice
{
public:
  using WriteFn = void (*)(void * context, const std::uint8_t * data, std::size_t length);
  using MicrosFn = std::uint32_t (*)();

  /// @param state_timeout_us  no State for this long -> integrators are reset, so a
  ///                          restarted simulation does not inherit old integral action
  PilDevice(WriteFn write, void * context, MicrosFn micros, std::uint32_t state_timeout_us);

  /// Feed one received byte; answers are written from inside this call.
  void receive(std::uint8_t byte);

  /// Call regularly (e.g. every loop() iteration): handles the State timeout.
  void poll();

  bool configured() const {return configured_;}
  bool active() const {return active_;}   ///< States arrive (no timeout)
  const Parser & parser() const {return parser_;}
  std::uint32_t states_handled() const {return states_handled_;}

private:
  void handle_state(const StateMsg & msg);
  void handle_config(const ConfigMsg & msg);
  void send(const std::uint8_t * frame, std::size_t length);

  WriteFn write_;
  void * context_;
  MicrosFn micros_;
  std::uint32_t state_timeout_us_;

  Parser parser_;
  ArmControlLaw law_;
  ArmControlLaw::Input input_;
  ArmControlLaw::Output output_;
  bool configured_{false};
  bool active_{false};
  std::uint32_t last_state_us_{0};
  std::uint32_t states_handled_{0};
  std::uint8_t tx_[kMaxFrame]{};
};

}  // namespace pil
}  // namespace arm_control

#endif  // ARM_CONTROL__PIL_DEVICE_HPP_
