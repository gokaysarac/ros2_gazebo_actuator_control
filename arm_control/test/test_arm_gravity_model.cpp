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

#include "arm_control/arm_gravity_model.hpp"

using arm_control::ArmGravityModel;
using arm_control::ArmGravityParams;

namespace
{
// Values from arm_description/urdf/arm_properties.xacro
ArmGravityParams arm_params()
{
  ArmGravityParams p;
  p.gravity = 9.81;
  p.upper_arm_mass = 2.0;
  p.upper_arm_com = 0.15;
  p.upper_arm_length = 0.30;
  p.forearm_mass = 1.2;
  p.forearm_com = 0.125;
  p.hand_mass = 0.4;
  p.hand_com = 0.295;
  return p;
}
}  // namespace

TEST(ArmGravityModel, FirstMoments)
{
  ArmGravityModel model(arm_params());
  EXPECT_NEAR(model.a1(), 2.0 * 0.15 + 1.6 * 0.30, 1e-12);    // 0.78 kg*m
  EXPECT_NEAR(model.a2(), 1.2 * 0.125 + 0.4 * 0.295, 1e-12);  // 0.268 kg*m
}

TEST(ArmGravityModel, HangingArmNeedsNoTorque)
{
  ArmGravityModel model(arm_params());
  double t1 = 1.0, t2 = 1.0;
  model.torques(0.0, 0.0, t1, t2);
  EXPECT_NEAR(t1, 0.0, 1e-12);
  EXPECT_NEAR(t2, 0.0, 1e-12);
}

TEST(ArmGravityModel, HorizontalArmMatchesHandCalculation)
{
  ArmGravityModel model(arm_params());
  double t1 = 0.0, t2 = 0.0;
  model.torques(M_PI / 2.0, 0.0, t1, t2);
  EXPECT_NEAR(t1, 10.28, 0.01);  // N*m, value used in Phase 2 equilibrium check
  EXPECT_NEAR(t2, 2.63, 0.01);
}

TEST(ArmGravityModel, TorqueIsGradientOfPotentialEnergy)
{
  ArmGravityModel model(arm_params());
  auto potential = [&model](double q1, double q2) {
      return -model.gravity() * (model.a1() * std::cos(q1) + model.a2() * std::cos(q1 + q2));
    };
  const double h = 1e-6;
  for (double q1 : {-0.8, 0.3, 1.2, 2.5}) {
    for (double q2 : {0.0, 0.7, 2.0}) {
      double t1 = 0.0, t2 = 0.0;
      model.torques(q1, q2, t1, t2);
      const double dv_dq1 = (potential(q1 + h, q2) - potential(q1 - h, q2)) / (2.0 * h);
      const double dv_dq2 = (potential(q1, q2 + h) - potential(q1, q2 - h)) / (2.0 * h);
      EXPECT_NEAR(t1, dv_dq1, 1e-6);
      EXPECT_NEAR(t2, dv_dq2, 1e-6);
    }
  }
}

TEST(ArmGravityModel, InvalidParamsAreRejected)
{
  ArmGravityModel model(arm_params());
  ArmGravityParams bad = arm_params();
  bad.forearm_mass = -1.0;
  EXPECT_FALSE(model.set_params(bad));
  EXPECT_NEAR(model.a2(), 0.268, 1e-12);  // old parameters kept
}
