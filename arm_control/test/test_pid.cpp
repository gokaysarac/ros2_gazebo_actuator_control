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
#include <limits>

#include "arm_control/pid.hpp"

using arm_control::Pid;
using arm_control::PidGains;

namespace
{
PidGains make_gains(double kp, double ki, double kd, double i_max, double u_max)
{
  PidGains g;
  g.kp = kp;
  g.ki = ki;
  g.kd = kd;
  g.i_max = i_max;
  g.u_max = u_max;
  return g;
}
}  // namespace

TEST(Pid, ProportionalAndDerivativeTerms)
{
  Pid pid(make_gains(10.0, 0.0, 2.0, 0.0, 100.0));
  EXPECT_DOUBLE_EQ(pid.update(0.5, 0.0, 0.001), 5.0);
  EXPECT_DOUBLE_EQ(pid.update(0.5, -1.0, 0.001), 3.0);  // 10*0.5 + 2*(-1)
}

TEST(Pid, IntegralAccumulatesWithKiTimesError)
{
  Pid pid(make_gains(0.0, 2.0, 0.0, 100.0, 100.0));
  for (int i = 0; i < 10; ++i) {
    pid.update(1.0, 0.0, 0.1);
  }
  EXPECT_NEAR(pid.integral_term(), 2.0, 1e-12);  // ki * e * t = 2 * 1 * 1 s
  EXPECT_NEAR(pid.last_output(), 2.0, 1e-12);
}

TEST(Pid, IntegralIsClampedToIMax)
{
  Pid pid(make_gains(0.0, 10.0, 0.0, 3.0, 100.0));
  for (int i = 0; i < 1000; ++i) {
    pid.update(1.0, 0.0, 0.01);
  }
  EXPECT_DOUBLE_EQ(pid.integral_term(), 3.0);
}

TEST(Pid, OutputIsSaturated)
{
  Pid pid(make_gains(100.0, 0.0, 0.0, 0.0, 5.0));
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, 0.001), 5.0);
  EXPECT_TRUE(pid.saturated());
  EXPECT_DOUBLE_EQ(pid.update(-1.0, 0.0, 0.001), -5.0);
  EXPECT_TRUE(pid.saturated());
  pid.update(0.01, 0.0, 0.001);
  EXPECT_FALSE(pid.saturated());
}

TEST(Pid, FeedforwardIsAddedBeforeSaturation)
{
  Pid pid(make_gains(1.0, 0.0, 0.0, 0.0, 10.0));
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, 0.001, 4.0), 5.0);
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, 0.001, 20.0), 10.0);
}

TEST(Pid, AntiWindupStopsIntegrationIntoSaturation)
{
  // P alone already saturates (kp*e = 10 > u_max = 5): the integral must not grow.
  Pid pid(make_gains(10.0, 5.0, 0.0, 100.0, 5.0));
  for (int i = 0; i < 1000; ++i) {
    pid.update(1.0, 0.0, 0.01);
  }
  EXPECT_DOUBLE_EQ(pid.integral_term(), 0.0);

  // As soon as the error reverses, the output reverses too (no windup delay).
  EXPECT_LT(pid.update(-0.1, 0.0, 0.01), 0.0);
}

TEST(Pid, IntegratorMayUnwindWhileSaturated)
{
  Pid pid(make_gains(0.0, 1.0, 0.0, 100.0, 100.0));
  for (int i = 0; i < 100; ++i) {
    pid.update(1.0, 0.0, 0.1);  // build up I = 10
  }
  ASSERT_NEAR(pid.integral_term(), 10.0, 1e-9);

  // A large positive feedforward saturates the output high. A negative error reduces I,
  // which moves the output back towards the linear range, so integration must be allowed.
  PidGains g = pid.gains();
  g.u_max = 1.0;
  ASSERT_TRUE(pid.set_gains(g));
  pid.update(-1.0, 0.0, 0.1, 50.0);  // saturated high, integral decreasing -> allowed
  EXPECT_NEAR(pid.integral_term(), 9.9, 1e-9);
}

TEST(Pid, NonPositiveDtSkipsIntegration)
{
  Pid pid(make_gains(1.0, 10.0, 0.0, 100.0, 100.0));
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, 0.0), 1.0);
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, -0.1), 1.0);
  EXPECT_DOUBLE_EQ(pid.integral_term(), 0.0);
}

TEST(Pid, NonFiniteInputGivesZeroOutput)
{
  Pid pid(make_gains(1.0, 1.0, 1.0, 10.0, 10.0));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(pid.update(nan, 0.0, 0.001), 0.0);
  EXPECT_DOUBLE_EQ(pid.update(1.0, nan, 0.001), 0.0);
  EXPECT_DOUBLE_EQ(pid.update(1.0, 0.0, std::numeric_limits<double>::infinity()), 0.0);
}

TEST(Pid, InvalidGainsAreRejected)
{
  Pid pid(make_gains(1.0, 0.0, 0.0, 0.0, 10.0));
  EXPECT_FALSE(pid.set_gains(make_gains(-1.0, 0.0, 0.0, 0.0, 10.0)));
  EXPECT_FALSE(pid.set_gains(make_gains(1.0, 0.0, 0.0, 0.0, 0.0)));
  EXPECT_FALSE(pid.set_gains(make_gains(std::nan(""), 0.0, 0.0, 0.0, 10.0)));
  EXPECT_DOUBLE_EQ(pid.gains().kp, 1.0);  // old gains kept
}

TEST(Pid, ReducingIMaxClampsStoredIntegral)
{
  Pid pid(make_gains(0.0, 1.0, 0.0, 10.0, 100.0));
  for (int i = 0; i < 100; ++i) {
    pid.update(1.0, 0.0, 0.1);
  }
  ASSERT_NEAR(pid.integral_term(), 10.0, 1e-9);
  ASSERT_TRUE(pid.set_gains(make_gains(0.0, 1.0, 0.0, 2.0, 100.0)));
  EXPECT_DOUBLE_EQ(pid.integral_term(), 2.0);
}

TEST(Pid, ResetClearsState)
{
  Pid pid(make_gains(1.0, 1.0, 0.0, 10.0, 10.0));
  pid.update(1.0, 0.0, 1.0);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.integral_term(), 0.0);
  EXPECT_DOUBLE_EQ(pid.last_output(), 0.0);
}

// Closed loop with a gravity-loaded pendulum (the arm's shoulder with the elbow straight):
//   I*q_ddot = u - m*g*d*sin(q) - b*q_dot
// Without gravity feedforward, only the integral term can cancel the gravity torque,
// so zero steady-state error demonstrates the integrator works in the loop.
TEST(Pid, ClosedLoopPendulumReachesSetpointWithoutSteadyStateError)
{
  const double inertia = 0.426;   // kg*m^2, arm about the shoulder
  const double mgd = 10.28;       // N*m, gravity torque with the arm horizontal
  const double damping = 0.05;    // N*m*s/rad
  const double dt = 0.001;        // s
  const double reference = 1.0;   // rad

  Pid pid(make_gains(61.0, 60.0, 9.2, 15.0, 40.0));
  double q = 0.0;
  double q_dot = 0.0;
  double max_q = 0.0;
  for (int k = 0; k < 10000; ++k) {  // 10 s
    const double u = pid.update(reference - q, -q_dot, dt);
    const double q_ddot = (u - mgd * std::sin(q) - damping * q_dot) / inertia;
    q_dot += q_ddot * dt;  // semi-implicit Euler
    q += q_dot * dt;
    max_q = std::max(max_q, q);
  }
  EXPECT_NEAR(q, reference, 1e-3);
  EXPECT_LT(max_q, reference * 1.25);  // overshoot below 25 %
  EXPECT_NEAR(pid.integral_term(), mgd * std::sin(reference), 0.05);  // I cancels gravity
}
