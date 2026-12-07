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

// Link benchmark without Gazebo: how fast can the MCU close the loop?
//
//   ros2 run arm_control pil_benchmark [--port /dev/ttyACM0] [--count 5000] [--csv file]
//
// Configures the MCU with realistic gains, then sends States back-to-back (each as soon as
// the previous reply arrived) and reports round-trip time, MCU compute time and errors.
// The arm "state" is a slow sine, so the control law does real work (sin/cos, saturation).

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "arm_control/pil_link.hpp"

namespace
{

constexpr int kBaud = 115200;              // ignored by USB CDC
constexpr int kConfigTimeoutMs = 2000;
constexpr int kReplyTimeoutUs = 20000;
constexpr double kSimulatedDt = 0.001;     // s, dt sent in every State

double percentile(std::vector<double> v, double p)
{
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  const auto i = static_cast<std::size_t>(p / 100.0 * static_cast<double>(v.size() - 1));
  return v[i];
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string port = "/dev/ttyACM0";
  std::string csv;
  int count = 5000;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
      port = argv[++i];
    } else if (std::strcmp(argv[i], "--count") == 0 && i + 1 < argc) {
      count = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
      csv = argv[++i];
    } else if (std::strncmp(argv[i], "--ros-args", 10) == 0) {
      break;
    } else {
      std::fprintf(stderr, "usage: pil_benchmark [--port P] [--count N] [--csv FILE]\n");
      return 2;
    }
  }

  // Same gains and gravity model as config/controllers.yaml.
  arm_control::PidGains gains[2];
  gains[0] = {61.0, 15.0, 9.2, 15.0, 40.0};
  gains[1] = {8.7, 2.0, 1.3, 5.0, 20.0};
  const arm_control::ArmGravityParams gravity{9.81, 2.0, 0.15, 0.3, 1.2, 0.125, 0.4, 0.295};

  arm_control::PilLink link;
  std::string error;
  if (!link.open(port, kBaud, error) ||
    !link.configure(arm_control::pil::make_config(gains, true, gravity, 1.0),
    kConfigTimeoutMs, error) ||
    !link.start(kReplyTimeoutUs, error))
  {
    std::fprintf(stderr, "pil_benchmark: %s\n", error.c_str());
    return 1;
  }

  std::vector<double> rtt_us;
  std::vector<double> compute_us;
  rtt_us.reserve(static_cast<std::size_t>(count));
  compute_us.reserve(static_cast<std::size_t>(count));
  arm_control::PilSample sample;
  std::uint64_t last_count = 0;
  const auto t0 = std::chrono::steady_clock::now();

  for (int k = 0; k < count; ++k) {
    arm_control::PilRequest r;
    r.time = k * kSimulatedDt;
    r.q_ref[0] = 1.0;
    r.q_ref[1] = 0.8;
    r.q[0] = 1.0 + 0.1 * std::sin(r.time);
    r.q[1] = 0.8 + 0.1 * std::cos(r.time);
    link.submit(r);
    // Wait for the reply to this request (busy-wait with short sleeps; this is a benchmark).
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (std::chrono::steady_clock::now() < deadline) {
      if (link.latest(sample) && sample.count > last_count) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
    if (sample.count > last_count) {
      last_count = sample.count;
      rtt_us.push_back(sample.round_trip_us);
      compute_us.push_back(sample.compute_us);
    }
  }
  const double seconds = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - t0).count();
  link.stop();
  const auto stats = link.stats();

  std::printf("port %s, %d requests in %.2f s -> %.0f closed loops/s\n", port.c_str(), count,
    seconds, static_cast<double>(stats.replies) / seconds);
  std::printf("replies %llu, timeouts %llu, unexpected %llu, crc errors %u, format errors %u\n",
    static_cast<unsigned long long>(stats.replies),   // NOLINT(runtime/int): printf format
    static_cast<unsigned long long>(stats.timeouts),  // NOLINT(runtime/int)
    static_cast<unsigned long long>(stats.unexpected),  // NOLINT(runtime/int)
    stats.crc_errors, stats.format_errors);
  std::printf("round trip [us]:     median %.0f  p95 %.0f  p99 %.0f  max %.0f\n",
    percentile(rtt_us, 50), percentile(rtt_us, 95), percentile(rtt_us, 99),
    percentile(rtt_us, 100));
  std::printf("MCU compute [us]:    median %.0f  p99 %.0f  max %.0f\n",
    percentile(compute_us, 50), percentile(compute_us, 99), percentile(compute_us, 100));

  if (!csv.empty()) {
    FILE * f = std::fopen(csv.c_str(), "w");
    if (f != nullptr) {
      std::fprintf(f, "round_trip_us,mcu_compute_us\n");
      for (std::size_t i = 0; i < rtt_us.size(); ++i) {
        std::fprintf(f, "%.1f,%.0f\n", rtt_us[i], compute_us[i]);
      }
      std::fclose(f);
    }
  }
  return stats.replies == static_cast<std::uint64_t>(count) ? 0 : 1;
}
