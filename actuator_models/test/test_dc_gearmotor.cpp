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

#include <cmath>
#include <memory>
#include <string>

#include "actuator_models/dc_gearmotor.hpp"
#include "actuator_models/factory.hpp"
#include "test_params.hpp"

using actuator_models::DcGearmotor;

namespace
{
std::unique_ptr<DcGearmotor> make_motor()
{
  DcGearmotor::Params p;
  std::string error;
  EXPECT_TRUE(DcGearmotor::params_from_map(test_params::dc_gearmotor(), p, error)) << error;
  return std::make_unique<DcGearmotor>(p);
}
constexpr double kDt = 0.001;  // s
}  // namespace

TEST(DcGearmotor, SteadyStateTorqueEqualsCommandAtStandstill)
{
  auto motor = make_motor();
  double tau = 0.0;
  for (int k = 0; k < 50; ++k) {
    tau = motor->update(10.0, 0.0, 0.0, kDt);
  }
  EXPECT_NEAR(tau, 10.0, 1e-6);
  EXPECT_NEAR(motor->current(), 10.0 / (0.05 * 100.0 * 0.8), 1e-6);  // 2.5 A
}

TEST(DcGearmotor, CurrentLoopIsFirstOrderLag)
{
  auto motor = make_motor();
  double tau = 0.0;
  for (int k = 0; k < 2; ++k) {  // 2 ms = one time constant
    tau = motor->update(10.0, 0.0, 0.0, kDt);
  }
  EXPECT_NEAR(tau, 10.0 * (1.0 - std::exp(-1.0)), 1e-6);  // 63.2 %
}

TEST(DcGearmotor, CurrentLimitCapsTorque)
{
  auto motor = make_motor();
  double tau = 0.0;
  for (int k = 0; k < 50; ++k) {
    tau = motor->update(100.0, 0.0, 0.0, kDt);
  }
  EXPECT_NEAR(tau, 10.0 * 4.0, 1e-6);  // i_max * kt*N*eta = 40 N*m
}

TEST(DcGearmotor, BackEmfReducesTorqueAtHighSpeed)
{
  auto motor = make_motor();
  const double q_dot = 4.5;  // rad/s at the joint = 450 rad/s at the motor
  double tau = 0.0;
  for (int k = 0; k < 50; ++k) {
    tau = motor->update(40.0, 0.0, q_dot, kDt);
  }
  // i <= (24 V - 0.05*450 V) / 0.5 Ohm = 3 A -> 12 N*m, minus friction.
  const double friction = motor->friction_torque(q_dot);
  EXPECT_NEAR(tau, 12.0 - friction, 1e-6);
  EXPECT_NEAR(motor->aux(1), 24.0, 1e-6);  // terminal voltage at the supply limit
}

TEST(DcGearmotor, FrictionOpposesMotion)
{
  auto motor = make_motor();
  EXPECT_LT(motor->update(0.0, 0.0, 1.0, kDt), -0.69);  // -(0.5 + 0.2*1)
  EXPECT_GT(motor->update(0.0, 0.0, -1.0, kDt), 0.69);
}

TEST(DcGearmotor, ResetDeliversTorqueImmediately)
{
  auto motor = make_motor();
  motor->reset(0.3, 0.0, 8.0);
  EXPECT_NEAR(motor->update(8.0, 0.3, 0.0, kDt), 8.0, 1e-6);
}

TEST(DcGearmotor, MissingParameterIsReported)
{
  auto map = test_params::dc_gearmotor();
  map.erase("gear_ratio");
  DcGearmotor::Params p;
  std::string error;
  EXPECT_FALSE(DcGearmotor::params_from_map(map, p, error));
  EXPECT_NE(error.find("gear_ratio"), std::string::npos);
}
