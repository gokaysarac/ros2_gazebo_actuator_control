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

#include "arm_control/virtual_mcu.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>

namespace arm_control
{

namespace
{
constexpr int kPollMs = 20;  // check the stop flag at least this often
}

VirtualMcu::~VirtualMcu()
{
  stop();
}

bool VirtualMcu::start(
  std::uint32_t state_timeout_us, std::uint32_t extra_delay_us, std::string & error)
{
  stop();
  master_fd_ = posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (master_fd_ < 0 || grantpt(master_fd_) != 0 || unlockpt(master_fd_) != 0) {
    error = std::string("pseudo-terminal: ") + std::strerror(errno);
    stop();
    return false;
  }
  char name[128];
  if (ptsname_r(master_fd_, name, sizeof(name)) != 0) {
    error = "ptsname_r failed";
    stop();
    return false;
  }
  slave_path_ = name;

  // Put the slave in raw mode right away: the default terminal settings would echo our
  // replies back and translate bytes (e.g. 0x0D -> 0x0A) before the client sets raw mode.
  slave_fd_ = ::open(name, O_RDWR | O_NOCTTY | O_CLOEXEC);
  termios tty{};
  if (slave_fd_ < 0 || tcgetattr(slave_fd_, &tty) != 0) {
    error = std::string("open slave: ") + std::strerror(errno);
    stop();
    return false;
  }
  cfmakeraw(&tty);
  tcsetattr(slave_fd_, TCSANOW, &tty);

  extra_delay_us_ = extra_delay_us;
  device_ = std::make_unique<pil::PilDevice>(&VirtualMcu::write_bytes, this,
      &VirtualMcu::micros, state_timeout_us);
  running_ = true;
  thread_ = std::thread(&VirtualMcu::run, this);
  return true;
}

void VirtualMcu::stop()
{
  running_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }
  if (slave_fd_ >= 0) {
    ::close(slave_fd_);
    slave_fd_ = -1;
  }
  if (master_fd_ >= 0) {
    ::close(master_fd_);
    master_fd_ = -1;
  }
}

void VirtualMcu::write_bytes(void * context, const std::uint8_t * data, std::size_t length)
{
  auto * self = static_cast<VirtualMcu *>(context);
  if (self->extra_delay_us_ > 0) {
    std::this_thread::sleep_for(std::chrono::microseconds(self->extra_delay_us_));
  }
  std::size_t written = 0;
  while (written < length) {
    const ssize_t n = ::write(self->master_fd_, data + written, length - written);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) {
        continue;
      }
      return;
    }
    written += static_cast<std::size_t>(n);
  }
}

std::uint32_t VirtualMcu::micros()
{
  // Like Arduino's micros(): 32-bit microsecond counter that wraps around.
  const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  return static_cast<std::uint32_t>(us);
}

void VirtualMcu::run()
{
  std::uint8_t buffer[256];
  while (running_) {
    pollfd pfd{master_fd_, POLLIN, 0};
    if (::poll(&pfd, 1, kPollMs) > 0 && (pfd.revents & POLLIN)) {
      const ssize_t n = ::read(master_fd_, buffer, sizeof(buffer));
      for (ssize_t i = 0; i < n; ++i) {
        device_->receive(buffer[i]);
      }
    }
    device_->poll();
    states_handled_ = device_->states_handled();
  }
}

}  // namespace arm_control
