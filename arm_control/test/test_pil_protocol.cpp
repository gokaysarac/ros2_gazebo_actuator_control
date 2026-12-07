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

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "arm_control/pil_device.hpp"
#include "arm_control/pil_protocol.hpp"

using arm_control::pil::ConfigAckMsg;
using arm_control::pil::ConfigMsg;
using arm_control::pil::MsgType;
using arm_control::pil::Parser;
using arm_control::pil::StateMsg;
using arm_control::pil::TorqueMsg;
namespace pil = arm_control::pil;

namespace
{

StateMsg example_state()
{
  StateMsg s;
  s.seq = 0xBEEF;
  s.dt = 0.001F;
  s.q_ref[0] = 1.2F;
  s.q_ref[1] = -0.5F;
  s.q_dot_ref[0] = 0.25F;
  s.q_dot_ref[1] = -3.0F;
  s.q[0] = 1.1F;
  s.q[1] = -0.4F;
  s.q_dot[0] = 0.2F;
  s.q_dot[1] = -2.5F;
  return s;
}

// Push bytes into a parser, return the number of complete frames found.
int feed(Parser & parser, const std::vector<std::uint8_t> & bytes)
{
  int frames = 0;
  for (auto b : bytes) {
    frames += parser.push(b) ? 1 : 0;
  }
  return frames;
}

std::vector<std::uint8_t> frame_of(const StateMsg & s)
{
  std::vector<std::uint8_t> f(pil::kMaxFrame);
  f.resize(pil::encode(s, f.data(), f.size()));
  return f;
}

}  // namespace

TEST(PilProtocol, Crc16MatchesStandardCheckValue)
{
  // CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1 (from the CRC catalogue).
  const std::uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(pil::crc16(text, sizeof(text)), 0x29B1);
}

TEST(PilProtocol, FrameSizesAreFixed)
{
  EXPECT_EQ(frame_of(example_state()).size(), pil::kStateLen + pil::kOverhead);
  EXPECT_EQ(pil::kStateLen, 38u);
  EXPECT_EQ(pil::kTorqueLen, 13u);
  EXPECT_EQ(pil::kConfigLen, 77u);
}

TEST(PilProtocol, StateRoundTripIsExact)
{
  const StateMsg in = example_state();
  Parser parser;
  ASSERT_EQ(feed(parser, frame_of(in)), 1);
  EXPECT_EQ(parser.type(), static_cast<std::uint8_t>(MsgType::kState));
  StateMsg out;
  ASSERT_TRUE(pil::decode(parser.payload(), parser.length(), out));
  EXPECT_EQ(out.seq, in.seq);
  EXPECT_EQ(out.dt, in.dt);  // bit-exact: floats are copied, not converted
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(out.q_ref[i], in.q_ref[i]);
    EXPECT_EQ(out.q_dot_ref[i], in.q_dot_ref[i]);
    EXPECT_EQ(out.q[i], in.q[i]);
    EXPECT_EQ(out.q_dot[i], in.q_dot[i]);
  }
}

TEST(PilProtocol, ByteOrderIsLittleEndian)
{
  const auto f = frame_of(example_state());
  EXPECT_EQ(f[0], pil::kSync0);
  EXPECT_EQ(f[1], pil::kSync1);
  EXPECT_EQ(f[2], 0x01);    // type State
  EXPECT_EQ(f[3], 38);      // length
  EXPECT_EQ(f[4], 0xEF);    // seq 0xBEEF, low byte first
  EXPECT_EQ(f[5], 0xBE);
}

TEST(PilProtocol, TorqueAndConfigRoundTrip)
{
  TorqueMsg t;
  t.seq = 7;
  t.tau[0] = 12.5F;
  t.tau[1] = -3.25F;
  t.flags = pil::kFlagSaturatedElbow;
  t.compute_us = 123;
  std::uint8_t buf[pil::kMaxFrame];
  Parser parser;
  std::size_t n = pil::encode(t, buf, sizeof(buf));
  TorqueMsg t2;
  bool got = false;
  for (std::size_t i = 0; i < n; ++i) {
    got = parser.push(buf[i]) || got;
  }
  ASSERT_TRUE(got);
  ASSERT_TRUE(pil::decode(parser.payload(), parser.length(), t2));
  EXPECT_EQ(t2.seq, 7);
  EXPECT_EQ(t2.tau[0], 12.5F);
  EXPECT_EQ(t2.tau[1], -3.25F);
  EXPECT_EQ(t2.flags, pil::kFlagSaturatedElbow);
  EXPECT_EQ(t2.compute_us, 123);

  arm_control::PidGains gains[2];
  gains[0] = {61.0, 15.0, 9.2, 15.0, 40.0};
  gains[1] = {8.7, 2.0, 1.3, 5.0, 20.0};
  arm_control::ArmGravityParams g{9.81, 2.0, 0.15, 0.3, 1.2, 0.125, 0.4, 0.295};
  const ConfigMsg c = pil::make_config(gains, true, g, 1.0);
  n = pil::encode(c, buf, sizeof(buf));
  got = false;
  for (std::size_t i = 0; i < n; ++i) {
    got = parser.push(buf[i]) || got;
  }
  ASSERT_TRUE(got);
  ConfigMsg c2;
  ASSERT_TRUE(pil::decode(parser.payload(), parser.length(), c2));
  arm_control::PidGains gains2[2];
  arm_control::ArmGravityParams g2;
  pil::read_config(c2, gains2, g2);
  EXPECT_NEAR(gains2[0].kd, 9.2, 1e-6);
  EXPECT_NEAR(gains2[1].u_max, 20.0, 1e-6);
  EXPECT_NEAR(g2.hand_com, 0.295, 1e-6);
  EXPECT_EQ(c2.gravity_enabled, 1);
}

TEST(PilProtocol, ParserFindsFramesInGarbageAndSplitInput)
{
  std::vector<std::uint8_t> stream = {0x00, 0xA5, 0x13, 0xA5, 0xA5};  // noise, false syncs
  const auto f = frame_of(example_state());
  stream.insert(stream.end(), f.begin(), f.end());
  stream.insert(stream.end(), {0x5A, 0xFF});  // more noise
  stream.insert(stream.end(), f.begin(), f.end());
  Parser parser;
  EXPECT_EQ(feed(parser, stream), 2);
  EXPECT_EQ(parser.crc_errors(), 0u);
}

TEST(PilProtocol, ParserRejectsCorruptedFrames)
{
  auto f = frame_of(example_state());
  f[10] ^= 0x04;  // one flipped bit in the payload
  Parser parser;
  EXPECT_EQ(feed(parser, f), 0);
  EXPECT_EQ(parser.crc_errors(), 1u);

  auto g = frame_of(example_state());
  g[3] = 20;  // wrong length for a State
  EXPECT_EQ(feed(parser, g), 0);
  EXPECT_EQ(parser.format_errors(), 1u);

  // And it recovers: the next good frame is accepted.
  EXPECT_EQ(feed(parser, frame_of(example_state())), 1);
}

namespace
{
struct Capture
{
  std::vector<std::uint8_t> bytes;
};
void capture_write(void * ctx, const std::uint8_t * data, std::size_t n)
{
  auto * c = static_cast<Capture *>(ctx);
  c->bytes.insert(c->bytes.end(), data, data + n);
}
std::uint32_t g_fake_us = 0;
std::uint32_t fake_micros() {return g_fake_us;}
}  // namespace

TEST(PilDevice, AnswersZeroTorqueUntilConfigured)
{
  Capture out;
  pil::PilDevice device(&capture_write, &out, &fake_micros, 100000);
  for (auto b : frame_of(example_state())) {
    device.receive(b);
  }
  Parser parser;
  ASSERT_EQ(feed(parser, out.bytes), 1);
  TorqueMsg t;
  ASSERT_TRUE(pil::decode(parser.payload(), parser.length(), t));
  EXPECT_EQ(t.seq, 0xBEEF);
  EXPECT_EQ(t.tau[0], 0.0F);
  EXPECT_EQ(t.tau[1], 0.0F);
  EXPECT_TRUE(t.flags & pil::kFlagNotConfigured);
}

TEST(PilDevice, ComputesTheSameTorqueAsTheControlLaw)
{
  arm_control::PidGains gains[2];
  gains[0] = {61.0, 15.0, 9.2, 15.0, 40.0};
  gains[1] = {8.7, 2.0, 1.3, 5.0, 20.0};
  arm_control::ArmGravityParams g{9.81, 2.0, 0.15, 0.3, 1.2, 0.125, 0.4, 0.295};

  Capture out;
  pil::PilDevice device(&capture_write, &out, &fake_micros, 100000);
  std::uint8_t buf[pil::kMaxFrame];
  const std::size_t n = pil::encode(pil::make_config(gains, true, g, 1.0), buf, sizeof(buf));
  for (std::size_t i = 0; i < n; ++i) {
    device.receive(buf[i]);
  }
  ASSERT_TRUE(device.configured());

  // Reference: the same law on the PC, fed with the same float-rounded values.
  arm_control::ArmControlLaw law;
  arm_control::PidGains gains_f[2];
  arm_control::ArmGravityParams g_f;
  pil::read_config(pil::make_config(gains, true, g, 1.0), gains_f, g_f);
  ASSERT_TRUE(law.set_gains(gains_f));
  ASSERT_TRUE(law.set_gravity_compensation(g_f, 1.0));

  Parser parser;
  for (int step = 0; step < 5; ++step) {
    StateMsg s = example_state();
    s.seq = static_cast<std::uint16_t>(step);
    out.bytes.clear();
    for (auto b : frame_of(s)) {
      device.receive(b);
    }
    ASSERT_EQ(feed(parser, out.bytes), 1);
    TorqueMsg t;
    ASSERT_TRUE(pil::decode(parser.payload(), parser.length(), t));

    arm_control::ArmControlLaw::Input in;
    arm_control::ArmControlLaw::Output o;
    for (int i = 0; i < 2; ++i) {
      in.q_ref[i] = s.q_ref[i];
      in.q_dot_ref[i] = s.q_dot_ref[i];
      in.q[i] = s.q[i];
      in.q_dot[i] = s.q_dot[i];
    }
    in.dt = s.dt;
    law.compute(in, o);
    EXPECT_EQ(t.seq, step);
    EXPECT_EQ(t.tau[0], static_cast<float>(o.tau[0]));  // identical code -> identical result
    EXPECT_EQ(t.tau[1], static_cast<float>(o.tau[1]));
  }
}

TEST(PilDevice, StateTimeoutResetsIntegrators)
{
  arm_control::PidGains gains[2];
  gains[0] = {0.0, 10.0, 0.0, 100.0, 100.0};   // pure integrator: tau = ki * sum(e*dt)
  gains[1] = {0.0, 10.0, 0.0, 100.0, 100.0};
  arm_control::ArmGravityParams g{};
  Capture out;
  g_fake_us = 0;
  pil::PilDevice device(&capture_write, &out, &fake_micros, 100000);
  std::uint8_t buf[pil::kMaxFrame];
  const std::size_t n = pil::encode(pil::make_config(gains, false, g, 1.0), buf, sizeof(buf));
  for (std::size_t i = 0; i < n; ++i) {
    device.receive(buf[i]);
  }

  StateMsg s;
  s.dt = 0.1F;
  s.q_ref[0] = 1.0F;  // constant error of 1 rad on the shoulder
  Parser parser;
  TorqueMsg t;
  for (int step = 0; step < 3; ++step) {
    out.bytes.clear();
    for (auto b : frame_of(s)) {
      device.receive(b);
    }
    ASSERT_EQ(feed(parser, out.bytes), 1);
    pil::decode(parser.payload(), parser.length(), t);
  }
  EXPECT_NEAR(t.tau[0], 3.0, 1e-5);  // 3 steps * 10 * 1 rad * 0.1 s

  g_fake_us = 200000;  // 200 ms without a State
  device.poll();
  EXPECT_FALSE(device.active());
  out.bytes.clear();
  for (auto b : frame_of(s)) {
    device.receive(b);
  }
  ASSERT_EQ(feed(parser, out.bytes), 1);
  pil::decode(parser.payload(), parser.length(), t);
  EXPECT_NEAR(t.tau[0], 1.0, 1e-5);  // integral restarted from zero
}
