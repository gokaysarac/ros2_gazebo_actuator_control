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

#ifndef ARM_CONTROL__VIRTUAL_MCU_HPP_
#define ARM_CONTROL__VIRTUAL_MCU_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "arm_control/pil_device.hpp"

namespace arm_control
{

/**
 * The MCU firmware logic (PilDevice) running on the PC behind a pseudo-terminal.
 *
 * A pseudo-terminal is a pair of connected devices: the PC side opens the "slave"
 * (e.g. /dev/pts/5) exactly like /dev/ttyACM0, and this class reads and writes the
 * "master" end. So the complete serial path (PilLink, protocol, PilDevice) can be tested
 * without the board, and in CI.
 *
 * `extra_delay_us` optionally delays every reply, to emulate a slower link.
 */
class VirtualMcu
{
public:
  VirtualMcu() = default;
  ~VirtualMcu();
  VirtualMcu(const VirtualMcu &) = delete;
  VirtualMcu & operator=(const VirtualMcu &) = delete;

  bool start(std::uint32_t state_timeout_us, std::uint32_t extra_delay_us, std::string & error);
  void stop();

  /// Path to open with SerialPort / PilLink, e.g. /dev/pts/5.
  const std::string & port() const {return slave_path_;}
  std::uint32_t states_handled() const {return states_handled_;}

private:
  static void write_bytes(void * context, const std::uint8_t * data, std::size_t length);
  static std::uint32_t micros();
  void run();

  int master_fd_{-1};
  int slave_fd_{-1};  // kept open so the pty survives the client closing and reopening
  std::string slave_path_;
  std::uint32_t extra_delay_us_{0};
  std::unique_ptr<pil::PilDevice> device_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  std::atomic<std::uint32_t> states_handled_{0};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__VIRTUAL_MCU_HPP_
