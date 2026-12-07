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

// Stand-in for the OpenRB-150: runs the firmware logic on the PC behind a pseudo-terminal.
//
//   ros2 run arm_control virtual_mcu [--link /tmp/virtual_mcu] [--delay-us N]
//
// then start the simulation with control_location:=mcu mcu_port:=/tmp/virtual_mcu.

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "arm_control/virtual_mcu.hpp"

namespace
{
std::atomic<bool> g_stop{false};
void on_signal(int) {g_stop = true;}

// Same value as the firmware's STATE_TIMEOUT_US.
constexpr std::uint32_t kStateTimeoutUs = 100000;
}  // namespace

int main(int argc, char ** argv)
{
  std::string link = "/tmp/virtual_mcu";
  std::uint32_t delay_us = 0;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--link") == 0 && i + 1 < argc) {
      link = argv[++i];
    } else if (std::strcmp(argv[i], "--delay-us") == 0 && i + 1 < argc) {
      delay_us = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 10));
    } else if (std::strncmp(argv[i], "--ros-args", 10) == 0) {
      break;  // started via ros2 run/launch: ignore ROS arguments
    } else {
      std::fprintf(stderr, "usage: virtual_mcu [--link PATH] [--delay-us N]\n");
      return 2;
    }
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  arm_control::VirtualMcu mcu;
  std::string error;
  if (!mcu.start(kStateTimeoutUs, delay_us, error)) {
    std::fprintf(stderr, "virtual_mcu: %s\n", error.c_str());
    return 1;
  }
  // A fixed symlink, because the /dev/pts/N number changes on every start.
  ::unlink(link.c_str());
  if (::symlink(mcu.port().c_str(), link.c_str()) != 0) {
    std::fprintf(stderr, "virtual_mcu: cannot create %s\n", link.c_str());
    return 1;
  }
  std::printf("virtual_mcu: serial port %s -> %s (reply delay %u us)\n", link.c_str(),
    mcu.port().c_str(), delay_us);
  std::fflush(stdout);

  std::uint32_t last = 0;
  while (!g_stop) {
    std::this_thread::sleep_for(std::chrono::seconds(1));
    const std::uint32_t n = mcu.states_handled();
    std::printf("virtual_mcu: %u states/s\n", n - last);
    std::fflush(stdout);
    last = n;
  }
  mcu.stop();
  ::unlink(link.c_str());
  return 0;
}
