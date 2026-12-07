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

#include "arm_control/arm_control_law.hpp"

using arm_control::ArmControlLaw;
using arm_control::ArmGravityParams;
using arm_control::Pid;
using arm_control::PidGains;

namespace
{
const PidGains kShoulder{61.0, 15.0, 9.2, 15.0, 40.0};
const PidGains kElbow{8.7, 2.0, 1.3, 5.0, 20.0};
const ArmGravityParams kGravity{9.81, 2.0, 0.15, 0.3, 1.2, 0.125, 0.4, 0.295};
}  // namespace

TEST(ArmControlLaw, MatchesSeparatePidPlusGravity)
{
  ArmControlLaw law;
  const PidGains gains[2] = {kShoulder, kElbow};
  ASSERT_TRUE(law.set_gains(gains));
  ASSERT_TRUE(law.set_gravity_compensation(kGravity, 1.0));

  Pid p0(kShoulder);
  Pid p1(kElbow);
  arm_control::ArmGravityModel model(kGravity);

  ArmControlLaw::Input in;
  ArmControlLaw::Output out;
  for (int k = 0; k < 50; ++k) {
    in.q_ref[0] = 1.0;
    in.q_ref[1] = 0.8;
    in.q_dot_ref[0] = 0.1;
    in.q[0] = 0.02 * k;
    in.q[1] = 0.01 * k;
    in.q_dot[0] = 0.3;
    in.q_dot[1] = -0.2;
    in.dt = 0.001;
    law.compute(in, out);

    double g0, g1;
    model.torques(in.q[0], in.q[1], g0, g1);
    const double t0 = p0.update(in.q_ref[0] - in.q[0], in.q_dot_ref[0] - in.q_dot[0], in.dt, g0);
    const double t1 = p1.update(in.q_ref[1] - in.q[1], in.q_dot_ref[1] - in.q_dot[1], in.dt, g1);
    EXPECT_DOUBLE_EQ(out.tau[0], t0);
    EXPECT_DOUBLE_EQ(out.tau[1], t1);
    EXPECT_DOUBLE_EQ(out.tau_gravity[0], g0);
  }
}

TEST(ArmControlLaw, RejectsInvalidGainsWithoutPartialUpdate)
{
  ArmControlLaw law;
  const PidGains good[2] = {kShoulder, kElbow};
  ASSERT_TRUE(law.set_gains(good));
  PidGains bad_elbow = kElbow;
  bad_elbow.u_max = -1.0;
  const PidGains bad[2] = {PidGains{1.0, 0.0, 0.0, 0.0, 1.0}, bad_elbow};
  EXPECT_FALSE(law.set_gains(bad));
  EXPECT_DOUBLE_EQ(law.pid(0).gains().kp, kShoulder.kp);  // shoulder untouched
}

TEST(ArmControlLaw, GravityDisabledGivesNoFeedforward)
{
  ArmControlLaw law;
  const PidGains gains[2] = {kShoulder, kElbow};
  ASSERT_TRUE(law.set_gains(gains));
  const double q[2] = {1.0, 0.5};
  double tau[2];
  law.gravity_torques(q, tau);
  EXPECT_DOUBLE_EQ(tau[0], 0.0);
  ASSERT_TRUE(law.set_gravity_compensation(kGravity, 0.5));
  law.gravity_torques(q, tau);
  EXPECT_GT(tau[0], 0.0);
  ArmGravityParams bad = kGravity;
  bad.hand_mass = -1.0;
  EXPECT_FALSE(law.set_gravity_compensation(bad, 1.0));
  EXPECT_FALSE(law.gravity_enabled());
}

TEST(ArmControlLaw, NanInputGivesZeroTorque)
{
  ArmControlLaw law;
  const PidGains gains[2] = {kShoulder, kElbow};
  ASSERT_TRUE(law.set_gains(gains));
  ArmControlLaw::Input in;
  ArmControlLaw::Output out;
  in.q[1] = std::nan("");
  in.dt = 0.001;
  law.compute(in, out);
  EXPECT_DOUBLE_EQ(out.tau[1], 0.0);
}
