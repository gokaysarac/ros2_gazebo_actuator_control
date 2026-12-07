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

#include "actuator_models/pneumatic_muscle_pair.hpp"
#include "test_params.hpp"

using actuator_models::PneumaticMusclePair;

namespace
{
std::unique_ptr<PneumaticMusclePair> make_pam(double cocontraction_pressure = 150e3)
{
  auto map = test_params::pneumatic_muscle();
  map["cocontraction_pressure"] = cocontraction_pressure;
  PneumaticMusclePair::Params p;
  std::string error;
  EXPECT_TRUE(PneumaticMusclePair::params_from_map(map, p, error)) << error;
  return std::make_unique<PneumaticMusclePair>(p);
}
constexpr double kDt = 0.001;  // s
constexpr double kPi = 3.14159265358979323846;
}  // namespace

TEST(PneumaticMusclePair, ForceAtRestLengthMatchesChouHannaford)
{
  auto pam = make_pam();
  const double alpha = 0.349;
  const double a = 3.0 / std::pow(std::tan(alpha), 2);
  const double b = 1.0 / std::pow(std::sin(alpha), 2);
  const double expected = 600e3 * kPi * 0.01 * 0.01 * (a - b);  // about 4.4 kN
  EXPECT_NEAR(pam->muscle_force(600e3, 0.0), expected, 1e-6 * expected);
}

TEST(PneumaticMusclePair, ForceDropsToZeroAtMaxContraction)
{
  auto pam = make_pam();
  const double eps_max = pam->max_contraction();
  EXPECT_GT(eps_max, 0.25);
  EXPECT_LT(eps_max, 0.35);
  EXPECT_NEAR(pam->muscle_force(600e3, eps_max), 0.0, 1e-6);
  EXPECT_DOUBLE_EQ(pam->muscle_force(600e3, eps_max + 0.05), 0.0);  // cannot push
  double previous = pam->muscle_force(600e3, 0.0);
  for (double eps = 0.02; eps < eps_max; eps += 0.02) {
    const double f = pam->muscle_force(600e3, eps);
    EXPECT_LT(f, previous);  // force decreases monotonically with contraction
    previous = f;
  }
}

TEST(PneumaticMusclePair, ZeroTorqueGivesCocontractionPressures)
{
  auto pam = make_pam();
  double p_f = 0.0, p_e = 0.0;
  pam->allocate_pressures(0.0, 0.0, p_f, p_e);
  EXPECT_NEAR(p_f, 150e3, 1e-6);
  EXPECT_NEAR(p_e, 150e3, 1e-6);
}

TEST(PneumaticMusclePair, AllocationInvertsStaticModel)
{
  auto pam = make_pam();
  for (double q : {-0.8, 0.0, 0.5, 1.0, 1.5}) {
    for (double tau : {-8.0, -2.0, 0.0, 3.0, 9.0}) {
      double p_f = 0.0, p_e = 0.0;
      pam->allocate_pressures(tau, q, p_f, p_e);
      EXPECT_GE(p_f, 0.0);
      EXPECT_GE(p_e, 0.0);
      EXPECT_LE(p_f, 600e3);
      EXPECT_LE(p_e, 600e3);
      EXPECT_NEAR(pam->static_torque(q, p_f, p_e), tau, 1e-6) << "q=" << q << " tau=" << tau;
    }
  }
}

TEST(PneumaticMusclePair, LargeTorqueSaturatesPressures)
{
  auto pam = make_pam();
  double p_f = 0.0, p_e = 0.0;
  pam->allocate_pressures(500.0, 0.0, p_f, p_e);
  EXPECT_DOUBLE_EQ(p_f, 600e3);
  EXPECT_DOUBLE_EQ(p_e, 0.0);
  EXPECT_LT(pam->static_torque(0.0, p_f, p_e), 500.0);
}

TEST(PneumaticMusclePair, PressureFollowsFirstOrderLag)
{
  auto pam = make_pam(0.0);
  pam->reset(0.0, 0.0, 0.0);
  double p_f_ref = 0.0, p_e_ref = 0.0;
  pam->allocate_pressures(10.0, 0.0, p_f_ref, p_e_ref);
  for (int k = 0; k < 40; ++k) {  // one time constant (40 ms)
    pam->update(10.0, 0.0, 0.0, kDt);
  }
  EXPECT_NEAR(pam->flexor_pressure(), p_f_ref * (1.0 - std::exp(-1.0)), 1e-3 * p_f_ref);
}

// Co-contraction makes the joint stiffer: same (zero) torque, larger restoring torque per rad.
TEST(PneumaticMusclePair, CocontractionIncreasesStiffness)
{
  auto stiffness = [](double p0) {
      auto pam = make_pam(p0);
      const double h = 1e-4;
      return -(pam->static_torque(h, p0, p0) - pam->static_torque(-h, p0, p0)) / (2.0 * h);
    };
  const double k_low = stiffness(100e3);
  const double k_high = stiffness(300e3);
  EXPECT_GT(k_low, 0.0);
  EXPECT_NEAR(k_high / k_low, 3.0, 1e-6);  // proportional to pressure in this model
}

TEST(PneumaticMusclePair, ResetDeliversTorqueImmediately)
{
  auto pam = make_pam();
  pam->reset(0.6, 0.0, 7.0);
  EXPECT_NEAR(pam->update(7.0, 0.6, 0.0, kDt), 7.0, 1e-6);
}
