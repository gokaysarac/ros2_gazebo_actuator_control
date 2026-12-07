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

#ifndef ARM_CONTROL__PIL_PROTOCOL_HPP_
#define ARM_CONTROL__PIL_PROTOCOL_HPP_

#include <cstddef>
#include <cstdint>

#include "arm_control/arm_control_law.hpp"

/**
 * Binary serial protocol between the PC (Gazebo + ros2_control) and the microcontroller
 * that runs the control law (processor-in-the-loop).
 *
 * Why binary and not text or micro-ROS: fixed-size frames are fast to parse on a 48 MHz
 * Cortex-M0+ with 32 KB RAM, need no heap, and give a constant, measurable transfer time.
 * micro-ROS needs far more RAM than the SAMD21 has.
 *
 * Frame:  | 0xA5 | 0x5A | type | len | payload (len bytes) | crc16 (LE) |
 *   crc16 = CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type, len and payload.
 *   All numbers little-endian, floats IEEE-754 binary32.
 *
 * Messages (each type has a fixed payload length):
 *   PC -> MCU  State     (0x01)  seq, dt, q_ref[2], q_dot_ref[2], q[2], q_dot[2]
 *   PC -> MCU  Config    (0x02)  PID gains, gravity model (resets the controller)
 *   MCU -> PC  Torque    (0x81)  seq of the answered State, tau[2], flags, compute time
 *   MCU -> PC  ConfigAck (0x82)  status, protocol version
 *
 * float32 on the wire: 7 significant digits (1e-7 rad at 1 rad) is far below the
 * sensor resolution of a real joint, and halves the frame size compared with double.
 */
namespace arm_control
{
namespace pil
{

constexpr std::uint8_t kProtocolVersion = 1;
constexpr std::uint8_t kSync0 = 0xA5;
constexpr std::uint8_t kSync1 = 0x5A;
constexpr std::size_t kJoints = ArmControlLaw::kJoints;

enum class MsgType : std::uint8_t
{
  kState = 0x01,
  kConfig = 0x02,
  kTorque = 0x81,
  kConfigAck = 0x82,
};

// Torque flags
constexpr std::uint8_t kFlagSaturatedShoulder = 0x01;
constexpr std::uint8_t kFlagSaturatedElbow = 0x02;
constexpr std::uint8_t kFlagNotConfigured = 0x04;  ///< no valid Config yet: tau = 0

// ConfigAck status
constexpr std::uint8_t kConfigOk = 0;
constexpr std::uint8_t kConfigInvalidGains = 1;
constexpr std::uint8_t kConfigInvalidGravity = 2;

struct StateMsg
{
  std::uint16_t seq{0};   ///< increments per message, wraps at 65535
  float dt{0.0F};         ///< time since the previous State (simulation time) [s]
  float q_ref[kJoints]{};
  float q_dot_ref[kJoints]{};
  float q[kJoints]{};
  float q_dot[kJoints]{};
};

struct TorqueMsg
{
  std::uint16_t seq{0};         ///< seq of the State this torque was computed from
  float tau[kJoints]{};         ///< [N*m]
  std::uint8_t flags{0};
  std::uint16_t compute_us{0};  ///< MCU time for the control law [us]
};

struct ConfigMsg
{
  float gains[kJoints][5]{};   ///< per joint: kp, ki, kd, i_max, u_max
  std::uint8_t gravity_enabled{0};
  float gravity_scale{1.0F};
  float gravity[8]{};          ///< ArmGravityParams in declaration order
};

struct ConfigAckMsg
{
  std::uint8_t status{kConfigOk};
  std::uint8_t version{kProtocolVersion};
};

// Payload lengths [bytes]
constexpr std::size_t kStateLen = 2 + 4 + 4 * 4 * kJoints;               // 38
constexpr std::size_t kConfigLen = 4 * 5 * kJoints + 1 + 4 + 4 * 8;      // 77
constexpr std::size_t kTorqueLen = 2 + 4 * kJoints + 1 + 2;              // 13
constexpr std::size_t kConfigAckLen = 2;
constexpr std::size_t kMaxPayload = kConfigLen;
constexpr std::size_t kOverhead = 6;                                     // sync, type, len, crc
constexpr std::size_t kMaxFrame = kMaxPayload + kOverhead;

/// Expected payload length of a message type, 0 for unknown types.
std::size_t payload_length(std::uint8_t type);

std::uint16_t crc16(const std::uint8_t * data, std::size_t length, std::uint16_t crc = 0xFFFF);

// Encode a message into a complete frame. Return the frame length, or 0 if `capacity` is
// too small.
std::size_t encode(const StateMsg & msg, std::uint8_t * buffer, std::size_t capacity);
std::size_t encode(const ConfigMsg & msg, std::uint8_t * buffer, std::size_t capacity);
std::size_t encode(const TorqueMsg & msg, std::uint8_t * buffer, std::size_t capacity);
std::size_t encode(const ConfigAckMsg & msg, std::uint8_t * buffer, std::size_t capacity);

// Decode a payload (as delivered by Parser). Return false if the length does not match.
bool decode(const std::uint8_t * payload, std::size_t length, StateMsg & msg);
bool decode(const std::uint8_t * payload, std::size_t length, ConfigMsg & msg);
bool decode(const std::uint8_t * payload, std::size_t length, TorqueMsg & msg);
bool decode(const std::uint8_t * payload, std::size_t length, ConfigAckMsg & msg);

// Conversions between the control law configuration and ConfigMsg.
ConfigMsg make_config(
  const PidGains (& gains)[kJoints], bool gravity_enabled, const ArmGravityParams & gravity,
  double gravity_scale);
void read_config(
  const ConfigMsg & msg, PidGains (&gains)[kJoints], ArmGravityParams & gravity);

/**
 * Byte-wise frame parser (state machine). Feed every received byte to push(); it returns
 * true when a complete frame with a valid CRC is available in type()/payload().
 *
 * Robust against a stream that starts mid-frame or contains garbage: it waits for the
 * sync bytes, rejects unknown types and wrong lengths, and drops frames with a bad CRC.
 * No heap: the buffer has the size of the largest frame.
 */
class Parser
{
public:
  bool push(std::uint8_t byte);

  std::uint8_t type() const {return type_;}
  const std::uint8_t * payload() const {return payload_;}
  std::size_t length() const {return length_;}

  std::uint32_t frames_ok() const {return frames_ok_;}
  std::uint32_t crc_errors() const {return crc_errors_;}
  std::uint32_t format_errors() const {return format_errors_;}  ///< unknown type, bad length

private:
  enum class State : std::uint8_t
  {kWaitSync0, kWaitSync1, kType, kLength, kPayload, kCrcLow, kCrcHigh};

  State state_{State::kWaitSync0};
  std::uint8_t type_{0};
  std::size_t length_{0};
  std::size_t received_{0};
  std::uint16_t crc_received_{0};
  std::uint8_t payload_[kMaxPayload]{};
  std::uint32_t frames_ok_{0};
  std::uint32_t crc_errors_{0};
  std::uint32_t format_errors_{0};
};

}  // namespace pil
}  // namespace arm_control

#endif  // ARM_CONTROL__PIL_PROTOCOL_HPP_
