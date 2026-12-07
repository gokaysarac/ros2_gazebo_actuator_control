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

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "actuator_models/series_elastic_actuator.hpp"
#include "test_params.hpp"

using actuator_models::SeriesElasticActuator;

namespace
{
std::unique_ptr<SeriesElasticActuator> make_sea()
{
  SeriesElasticActuator::Params p;
  std::string error;
  EXPECT_TRUE(SeriesElasticActuator::params_from_map(test_params::series_elastic(), p, error))
    << error;
  return std::make_unique<SeriesElasticActuator>(p);
}
constexpr double kDt = 0.001;  // s
}  // namespace

// Joint held fixed (q = 0): the classic SEA torque-step test.
TEST(SeriesElasticActuator, TorqueStepWithLockedJoint)
{
  auto sea = make_sea();
  const double command = 10.0;
  double tau = 0.0, peak = 0.0, settle_time = -1.0;
  for (int k = 1; k <= 500; ++k) {
    tau = sea->update(command, 0.0, 0.0, kDt);
    peak = std::max(peak, tau);
    const bool inside = std::abs(tau - command) <= 0.02 * command;
    if (!inside) {
      settle_time = -1.0;
    } else if (settle_time < 0.0) {
      settle_time = k * kDt;
    }
  }
  EXPECT_NEAR(tau, command, 0.01);
  EXPECT_NEAR(sea->deflection(0.0), command / 300.0, 1e-4);  // spring torque = k * deflection
  EXPECT_LT(peak, 1.2 * command);                           // overshoot below 20 %
  EXPECT_GT(settle_time, 0.0);
  EXPECT_LT(settle_time, 0.2);                              // settles within 200 ms
}

TEST(SeriesElasticActuator, MotorTorqueLimitCapsSpringTorque)
{
  auto sea = make_sea();
  double tau = 0.0;
  for (int k = 0; k < 2000; ++k) {
    tau = sea->update(100.0, 0.0, 0.0, kDt);
  }
  EXPECT_LE(tau, 40.0 + 1e-6);  // peak motor torque 10 A * 4 N*m/A
  EXPECT_NEAR(tau, 40.0, 0.5);
}

// With zero torque command the motor follows the moving joint: the actuator is backdrivable
// and the joint feels (almost) no torque. This "low output impedance" is the SEA's purpose.
TEST(SeriesElasticActuator, ZeroTorqueModeFollowsMovingJoint)
{
  auto sea = make_sea();
  double q = 0.0, tau = 0.0;
  const double q_dot = 1.0;
  for (int k = 0; k < 1000; ++k) {
    tau = sea->update(0.0, q, q_dot, kDt);
    q += q_dot * kDt;
  }
  EXPECT_LT(std::abs(tau), 0.2);
}

TEST(SeriesElasticActuator, ResetPreloadsSpring)
{
  auto sea = make_sea();
  sea->reset(0.5, 0.0, 6.0);
  EXPECT_NEAR(sea->spring_torque(0.5, 0.0), 6.0, 1e-9);
  EXPECT_NEAR(sea->update(6.0, 0.5, 0.0, kDt), 6.0, 0.05);
}
