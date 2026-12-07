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

#include "arm_control/pid.hpp"

#include <cmath>

namespace arm_control
{

namespace
{

double clamp(double value, double low, double high)
{
  return value < low ? low : (value > high ? high : value);
}

}  // namespace

bool gains_valid(const PidGains & g)
{
  const double values[] = {g.kp, g.ki, g.kd, g.i_max, g.u_max};
  for (double v : values) {
    if (!std::isfinite(v) || v < 0.0) {
      return false;
    }
  }
  return g.u_max > 0.0;
}

Pid::Pid(const PidGains & gains)
{
  set_gains(gains);
}

bool Pid::set_gains(const PidGains & gains)
{
  if (!gains_valid(gains)) {
    return false;
  }
  gains_ = gains;
  // A smaller i_max must take effect immediately, otherwise a large stored
  // integral would keep pushing until it decays.
  i_term_ = clamp(i_term_, -gains_.i_max, gains_.i_max);
  return true;
}

void Pid::reset()
{
  i_term_ = 0.0;
  output_ = 0.0;
  saturated_ = false;
}

double Pid::update(double error, double error_dot, double dt, double feedforward)
{
  // Fail-safe: a NaN/inf measurement must never reach the actuator.
  if (!std::isfinite(error) || !std::isfinite(error_dot) || !std::isfinite(feedforward) ||
    !std::isfinite(dt))
  {
    output_ = 0.0;
    saturated_ = false;
    return output_;
  }

  const double p_term = gains_.kp * error;
  const double d_term = gains_.kd * error_dot;

  if (dt > 0.0) {
    // Candidate integral after this step (rectangular / forward-Euler integration).
    const double i_candidate = clamp(i_term_ + gains_.ki * error * dt, -gains_.i_max, gains_.i_max);
    const double u_candidate = p_term + i_candidate + d_term + feedforward;

    // Conditional integration: reject the update only if the output would be saturated
    // AND the integral moves in the direction of that saturation. Integrating back out
    // of saturation is always allowed, so the integrator never gets "stuck".
    const bool winds_up_high = u_candidate > gains_.u_max && i_candidate > i_term_;
    const bool winds_up_low = u_candidate < -gains_.u_max && i_candidate < i_term_;
    if (!winds_up_high && !winds_up_low) {
      i_term_ = i_candidate;
    }
  }

  const double u_unsaturated = p_term + i_term_ + d_term + feedforward;
  output_ = clamp(u_unsaturated, -gains_.u_max, gains_.u_max);
  saturated_ = output_ != u_unsaturated;
  return output_;
}

}  // namespace arm_control
