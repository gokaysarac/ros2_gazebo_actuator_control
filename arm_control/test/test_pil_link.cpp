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

// End-to-end test of the serial path without hardware:
// PilLink (PC side) <-> pseudo-terminal <-> VirtualMcu (firmware logic).

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <thread>

#include "arm_control/pil_link.hpp"
#include "arm_control/virtual_mcu.hpp"

using arm_control::PilLink;
using arm_control::PilRequest;
using arm_control::PilSample;
using arm_control::VirtualMcu;

namespace
{

constexpr int kBaud = 115200;

arm_control::pil::ConfigMsg test_config()
{
  arm_control::PidGains gains[2];
  gains[0] = {61.0, 15.0, 9.2, 15.0, 40.0};
  gains[1] = {8.7, 2.0, 1.3, 5.0, 20.0};
  arm_control::ArmGravityParams g{9.81, 2.0, 0.15, 0.3, 1.2, 0.125, 0.4, 0.295};
  return arm_control::pil::make_config(gains, true, g, 1.0);
}

// Submit a request and wait (up to 1 s) until a reply for it arrives.
bool exchange(PilLink & link, const PilRequest & request, PilSample & sample)
{
  PilSample before;
  while (!link.latest(before)) {}
  link.submit(request);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (std::chrono::steady_clock::now() < deadline) {
    if (link.latest(sample) && sample.count > before.count) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  return false;
}

}  // namespace

TEST(PilLink, ConfigureAndExchangeWithVirtualMcu)
{
  VirtualMcu mcu;
  std::string error;
  ASSERT_TRUE(mcu.start(100000, 0, error)) << error;

  PilLink link;
  ASSERT_TRUE(link.open(mcu.port(), kBaud, error)) << error;
  ASSERT_TRUE(link.configure(test_config(), 1000, error)) << error;
  ASSERT_TRUE(link.start(20000, error)) << error;

  // Arm hanging still at q = 0 with reference 0: only gravity (0 at q = 0) -> tau = 0.
  PilRequest r;
  r.time = 1.0;
  PilSample s;
  ASSERT_TRUE(exchange(link, r, s));
  EXPECT_NEAR(s.tau[0], 0.0, 1e-6);
  EXPECT_EQ(s.state_time, 1.0);
  EXPECT_GT(s.round_trip_us, 0.0);

  // Elbow error of 0.1 rad: P term 8.7 * 0.1 plus gravity at q2 = 0 (0) -> 0.87 N*m.
  r.q_ref[1] = 0.1;
  r.time = 1.001;
  ASSERT_TRUE(exchange(link, r, s));
  EXPECT_NEAR(s.tau[1], 0.87, 1e-3);  // (+ at most ki*e*dt = 2e-4 of integral)

  link.stop();
  const auto stats = link.stats();
  EXPECT_EQ(stats.sent, 2u);
  EXPECT_EQ(stats.replies, 2u);
  EXPECT_EQ(stats.timeouts, 0u);
  EXPECT_EQ(stats.crc_errors, 0u);
  EXPECT_FALSE(stats.failed);
}

TEST(PilLink, OnlyOneRequestInFlightWhenMcuIsSlow)
{
  VirtualMcu mcu;
  std::string error;
  ASSERT_TRUE(mcu.start(100000, 5000, error)) << error;  // MCU answers after 5 ms

  PilLink link;
  ASSERT_TRUE(link.open(mcu.port(), kBaud, error)) << error;
  ASSERT_TRUE(link.configure(test_config(), 2000, error)) << error;
  ASSERT_TRUE(link.start(50000, error)) << error;

  // A 1 kHz loop submitting for 100 ms: most requests are replaced, none pile up.
  PilRequest r;
  for (int k = 0; k < 100; ++k) {
    r.time = 0.001 * k;
    link.submit(r);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  link.stop();
  const auto stats = link.stats();
  EXPECT_LT(stats.sent, 30u);           // ~100 ms / 5 ms = ~20 round trips, not 100
  EXPECT_GE(stats.replies + 1, stats.sent);
  EXPECT_EQ(stats.timeouts, 0u);

  PilSample s;
  ASSERT_TRUE(link.latest(s));
  EXPECT_GT(s.round_trip_us, 4000.0);   // the delay is visible in the measured round trip
}

TEST(PilLink, ConfigureFailsWithoutMcu)
{
  VirtualMcu mcu;
  std::string error;
  ASSERT_TRUE(mcu.start(100000, 0, error)) << error;
  const std::string port = mcu.port();

  PilLink link;
  ASSERT_TRUE(link.open(port, kBaud, error)) << error;
  mcu.stop();  // nobody answers now
  EXPECT_FALSE(link.configure(test_config(), 100, error));
  EXPECT_FALSE(error.empty());
}
