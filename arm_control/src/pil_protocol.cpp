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

#include "arm_control/pil_protocol.hpp"

#include <cstring>
#include <limits>

namespace arm_control
{
namespace pil
{

static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
  "The protocol needs IEEE-754 binary32 floats");

namespace
{

// Explicit little-endian (de)serialisation: independent of the CPU's byte order and of
// struct padding, so PC (x86-64) and MCU (ARM Cortex-M0+) agree byte for byte.
class Writer
{
public:
  explicit Writer(std::uint8_t * p)
  : p_(p) {}
  void u8(std::uint8_t v) {*p_++ = v;}
  void u16(std::uint16_t v)
  {
    u8(static_cast<std::uint8_t>(v & 0xFFU));
    u8(static_cast<std::uint8_t>(v >> 8));
  }
  void u32(std::uint32_t v)
  {
    u16(static_cast<std::uint16_t>(v & 0xFFFFU));
    u16(static_cast<std::uint16_t>(v >> 16));
  }
  void f32(float v)
  {
    std::uint32_t bits;
    std::memcpy(&bits, &v, sizeof(bits));  // bit copy, no conversion
    u32(bits);
  }

private:
  std::uint8_t * p_;
};

class Reader
{
public:
  explicit Reader(const std::uint8_t * p)
  : p_(p) {}
  std::uint8_t u8() {return *p_++;}
  std::uint16_t u16()
  {
    const std::uint16_t lo = u8();
    const std::uint16_t hi = u8();
    return static_cast<std::uint16_t>(lo | (hi << 8));
  }
  std::uint32_t u32()
  {
    const std::uint32_t lo = u16();
    const std::uint32_t hi = u16();
    return lo | (hi << 16);
  }
  float f32()
  {
    const std::uint32_t bits = u32();
    float v;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
  }

private:
  const std::uint8_t * p_;
};

// Write sync, type, length; the caller fills the payload; finish() appends the CRC.
std::uint8_t * begin_frame(std::uint8_t * buffer, MsgType type, std::size_t length)
{
  buffer[0] = kSync0;
  buffer[1] = kSync1;
  buffer[2] = static_cast<std::uint8_t>(type);
  buffer[3] = static_cast<std::uint8_t>(length);
  return buffer + 4;
}

std::size_t finish_frame(std::uint8_t * buffer, std::size_t length)
{
  const std::uint16_t crc = crc16(buffer + 2, length + 2);  // type, len, payload
  buffer[4 + length] = static_cast<std::uint8_t>(crc & 0xFFU);
  buffer[5 + length] = static_cast<std::uint8_t>(crc >> 8);
  return length + kOverhead;
}

}  // namespace

std::size_t payload_length(std::uint8_t type)
{
  switch (static_cast<MsgType>(type)) {
    case MsgType::kState: return kStateLen;
    case MsgType::kConfig: return kConfigLen;
    case MsgType::kTorque: return kTorqueLen;
    case MsgType::kConfigAck: return kConfigAckLen;
  }
  return 0;
}

std::uint16_t crc16(const std::uint8_t * data, std::size_t length, std::uint16_t crc)
{
  // Bitwise CRC-16/CCITT-FALSE. A 256-entry table would be faster, but this costs only a
  // few microseconds per frame on the MCU and needs no 512-byte table in its small RAM.
  for (std::size_t i = 0; i < length; ++i) {
    crc = static_cast<std::uint16_t>(crc ^ (static_cast<std::uint16_t>(data[i]) << 8));
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ?
        static_cast<std::uint16_t>((crc << 1) ^ 0x1021U) :
        static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::size_t encode(const StateMsg & msg, std::uint8_t * buffer, std::size_t capacity)
{
  if (capacity < kStateLen + kOverhead) {
    return 0;
  }
  Writer w(begin_frame(buffer, MsgType::kState, kStateLen));
  w.u16(msg.seq);
  w.f32(msg.dt);
  for (float v : msg.q_ref) {
    w.f32(v);
  }
  for (float v : msg.q_dot_ref) {
    w.f32(v);
  }
  for (float v : msg.q) {
    w.f32(v);
  }
  for (float v : msg.q_dot) {
    w.f32(v);
  }
  return finish_frame(buffer, kStateLen);
}

std::size_t encode(const ConfigMsg & msg, std::uint8_t * buffer, std::size_t capacity)
{
  if (capacity < kConfigLen + kOverhead) {
    return 0;
  }
  Writer w(begin_frame(buffer, MsgType::kConfig, kConfigLen));
  for (const auto & joint : msg.gains) {
    for (float v : joint) {
      w.f32(v);
    }
  }
  w.u8(msg.gravity_enabled);
  w.f32(msg.gravity_scale);
  for (float v : msg.gravity) {
    w.f32(v);
  }
  return finish_frame(buffer, kConfigLen);
}

std::size_t encode(const TorqueMsg & msg, std::uint8_t * buffer, std::size_t capacity)
{
  if (capacity < kTorqueLen + kOverhead) {
    return 0;
  }
  Writer w(begin_frame(buffer, MsgType::kTorque, kTorqueLen));
  w.u16(msg.seq);
  for (float v : msg.tau) {
    w.f32(v);
  }
  w.u8(msg.flags);
  w.u16(msg.compute_us);
  return finish_frame(buffer, kTorqueLen);
}

std::size_t encode(const ConfigAckMsg & msg, std::uint8_t * buffer, std::size_t capacity)
{
  if (capacity < kConfigAckLen + kOverhead) {
    return 0;
  }
  Writer w(begin_frame(buffer, MsgType::kConfigAck, kConfigAckLen));
  w.u8(msg.status);
  w.u8(msg.version);
  return finish_frame(buffer, kConfigAckLen);
}

bool decode(const std::uint8_t * payload, std::size_t length, StateMsg & msg)
{
  if (length != kStateLen) {
    return false;
  }
  Reader r(payload);
  msg.seq = r.u16();
  msg.dt = r.f32();
  for (float & v : msg.q_ref) {
    v = r.f32();
  }
  for (float & v : msg.q_dot_ref) {
    v = r.f32();
  }
  for (float & v : msg.q) {
    v = r.f32();
  }
  for (float & v : msg.q_dot) {
    v = r.f32();
  }
  return true;
}

bool decode(const std::uint8_t * payload, std::size_t length, ConfigMsg & msg)
{
  if (length != kConfigLen) {
    return false;
  }
  Reader r(payload);
  for (auto & joint : msg.gains) {
    for (float & v : joint) {
      v = r.f32();
    }
  }
  msg.gravity_enabled = r.u8();
  msg.gravity_scale = r.f32();
  for (float & v : msg.gravity) {
    v = r.f32();
  }
  return true;
}

bool decode(const std::uint8_t * payload, std::size_t length, TorqueMsg & msg)
{
  if (length != kTorqueLen) {
    return false;
  }
  Reader r(payload);
  msg.seq = r.u16();
  for (float & v : msg.tau) {
    v = r.f32();
  }
  msg.flags = r.u8();
  msg.compute_us = r.u16();
  return true;
}

bool decode(const std::uint8_t * payload, std::size_t length, ConfigAckMsg & msg)
{
  if (length != kConfigAckLen) {
    return false;
  }
  Reader r(payload);
  msg.status = r.u8();
  msg.version = r.u8();
  return true;
}

ConfigMsg make_config(
  const PidGains (& gains)[kJoints], bool gravity_enabled, const ArmGravityParams & gravity,
  double gravity_scale)
{
  ConfigMsg msg;
  for (std::size_t i = 0; i < kJoints; ++i) {
    msg.gains[i][0] = static_cast<float>(gains[i].kp);
    msg.gains[i][1] = static_cast<float>(gains[i].ki);
    msg.gains[i][2] = static_cast<float>(gains[i].kd);
    msg.gains[i][3] = static_cast<float>(gains[i].i_max);
    msg.gains[i][4] = static_cast<float>(gains[i].u_max);
  }
  msg.gravity_enabled = gravity_enabled ? 1U : 0U;
  msg.gravity_scale = static_cast<float>(gravity_scale);
  const double values[8] = {
    gravity.gravity, gravity.upper_arm_mass, gravity.upper_arm_com, gravity.upper_arm_length,
    gravity.forearm_mass, gravity.forearm_com, gravity.hand_mass, gravity.hand_com};
  for (std::size_t i = 0; i < 8; ++i) {
    msg.gravity[i] = static_cast<float>(values[i]);
  }
  return msg;
}

void read_config(const ConfigMsg & msg, PidGains (& gains)[kJoints], ArmGravityParams & gravity)
{
  for (std::size_t i = 0; i < kJoints; ++i) {
    gains[i].kp = msg.gains[i][0];
    gains[i].ki = msg.gains[i][1];
    gains[i].kd = msg.gains[i][2];
    gains[i].i_max = msg.gains[i][3];
    gains[i].u_max = msg.gains[i][4];
  }
  gravity.gravity = msg.gravity[0];
  gravity.upper_arm_mass = msg.gravity[1];
  gravity.upper_arm_com = msg.gravity[2];
  gravity.upper_arm_length = msg.gravity[3];
  gravity.forearm_mass = msg.gravity[4];
  gravity.forearm_com = msg.gravity[5];
  gravity.hand_mass = msg.gravity[6];
  gravity.hand_com = msg.gravity[7];
}

bool Parser::push(std::uint8_t byte)
{
  switch (state_) {
    case State::kWaitSync0:
      if (byte == kSync0) {
        state_ = State::kWaitSync1;
      }
      return false;
    case State::kWaitSync1:
      // "A5 A5 5A" must still be found: a repeated first sync byte keeps us waiting here.
      if (byte == kSync1) {
        state_ = State::kType;
      } else if (byte != kSync0) {
        state_ = State::kWaitSync0;
      }
      return false;
    case State::kType:
      type_ = byte;
      state_ = State::kLength;
      return false;
    case State::kLength:
      length_ = byte;
      received_ = 0;
      // Every type has a fixed length; anything else is a corrupted or foreign frame.
      if (length_ == 0 || length_ > kMaxPayload || length_ != payload_length(type_)) {
        ++format_errors_;
        state_ = State::kWaitSync0;
        return false;
      }
      state_ = State::kPayload;
      return false;
    case State::kPayload:
      payload_[received_++] = byte;
      if (received_ == length_) {
        state_ = State::kCrcLow;
      }
      return false;
    case State::kCrcLow:
      crc_received_ = byte;
      state_ = State::kCrcHigh;
      return false;
    case State::kCrcHigh: {
        crc_received_ = static_cast<std::uint16_t>(crc_received_ | (byte << 8));
        state_ = State::kWaitSync0;
        const std::uint8_t header[2] = {type_, static_cast<std::uint8_t>(length_)};
        const std::uint16_t crc = crc16(payload_, length_, crc16(header, 2));
        if (crc != crc_received_) {
          ++crc_errors_;
          return false;
        }
        ++frames_ok_;
        return true;
      }
  }
  return false;
}

}  // namespace pil
}  // namespace arm_control
