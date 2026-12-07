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

#ifndef ARM_CONTROL__SERIAL_PORT_HPP_
#define ARM_CONTROL__SERIAL_PORT_HPP_

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace arm_control
{

/**
 * Minimal POSIX serial port (Linux), raw 8N1, non-blocking.
 *
 * Plain termios instead of a library: no new dependency, and the few settings that matter
 * for a binary protocol are visible here. "Raw" mode switches off everything a terminal
 * would do to the bytes (line buffering, echo, CR/LF translation, XON/XOFF), otherwise
 * binary frames would be corrupted.
 */
class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort();
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// Open and configure. `baud` is ignored by USB CDC devices (the OpenRB-150's native USB
  /// always runs at USB speed) but matters for real UARTs.
  bool open(const std::string & path, int baud, std::string & error);
  void close();
  bool is_open() const {return fd_ >= 0;}
  int fd() const {return fd_;}

  /// Write all bytes (retries partial writes for up to `timeout_ms`). False on error/timeout.
  bool write_all(const std::uint8_t * data, std::size_t length, int timeout_ms);

  /// Read what is available (non-blocking). Returns bytes read, 0 if none, -1 on error.
  ssize_t read_some(std::uint8_t * buffer, std::size_t capacity);

  /// Discard unread input (e.g. stale bytes from before the connection was opened).
  void flush_input();

private:
  int fd_{-1};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__SERIAL_PORT_HPP_
