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

#include "arm_control/pil_link.hpp"

#include <poll.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>

namespace arm_control
{

namespace
{

std::int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

constexpr int kWriteTimeoutMs = 5;        // a State frame is 44 bytes; USB takes them at once
constexpr int kIdleWakeupMs = 100;        // check the stop flag at least this often
constexpr std::size_t kReadChunk = 256;   // bytes per read() call
constexpr int kConfigAttempts = 3;        // the MCU may miss the first frame after opening

}  // namespace

PilLink::PilLink()
{
  event_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
}

PilLink::~PilLink()
{
  stop();
  if (event_fd_ >= 0) {
    ::close(event_fd_);
  }
}

bool PilLink::open(const std::string & port, int baud, std::string & error)
{
  if (event_fd_ < 0) {
    error = "eventfd failed";
    return false;
  }
  return port_.open(port, baud, error);
}

bool PilLink::configure(const pil::ConfigMsg & config, int timeout_ms, std::string & error)
{
  if (running_) {
    error = "configure() while the link is running";
    return false;
  }
  if (!port_.is_open()) {
    error = "port not open";
    return false;
  }
  std::uint8_t frame[pil::kMaxFrame];
  const std::size_t length = pil::encode(config, frame, sizeof(frame));
  const int attempt_ms = std::max(1, timeout_ms / kConfigAttempts);

  for (int attempt = 0; attempt < kConfigAttempts; ++attempt) {
    port_.flush_input();
    if (!port_.write_all(frame, length, kWriteTimeoutMs * 10)) {
      error = "write failed";
      return false;
    }
    const std::int64_t deadline = now_ns() + static_cast<std::int64_t>(attempt_ms) * 1000000;
    while (now_ns() < deadline) {
      pollfd pfd{port_.fd(), POLLIN, 0};
      const int wait_ms = static_cast<int>(std::max<std::int64_t>(
          1, (deadline - now_ns()) / 1000000));
      if (::poll(&pfd, 1, wait_ms) <= 0) {
        continue;
      }
      std::uint8_t buffer[kReadChunk];
      const ssize_t n = port_.read_some(buffer, sizeof(buffer));
      if (n < 0) {
        error = "read failed";
        return false;
      }
      for (ssize_t i = 0; i < n; ++i) {
        if (!parser_.push(buffer[i]) ||
          parser_.type() != static_cast<std::uint8_t>(pil::MsgType::kConfigAck))
        {
          continue;  // e.g. late Torque frames from an earlier session
        }
        pil::ConfigAckMsg ack;
        pil::decode(parser_.payload(), parser_.length(), ack);
        if (ack.version != pil::kProtocolVersion) {
          error = "protocol version mismatch: MCU " + std::to_string(ack.version) +
            ", PC " + std::to_string(pil::kProtocolVersion) + " (reflash the firmware)";
          return false;
        }
        if (ack.status != pil::kConfigOk) {
          error = "MCU rejected the configuration (status " + std::to_string(ack.status) + ")";
          return false;
        }
        return true;
      }
    }
  }
  error = "no ConfigAck from the MCU within " + std::to_string(timeout_ms) +
    " ms (firmware flashed? right port?)";
  return false;
}

bool PilLink::start(int reply_timeout_us, std::string & error)
{
  if (running_) {
    return true;
  }
  if (!port_.is_open()) {
    error = "port not open";
    return false;
  }
  reply_timeout_us_ = reply_timeout_us;
  in_flight_ = false;
  have_last_sent_ = false;
  {
    std::lock_guard<std::mutex> lock(request_mutex_);
    request_pending_ = false;
  }
  {
    std::lock_guard<std::mutex> lock(sample_mutex_);
    sample_ = PilSample();
  }
  failed_ = false;
  running_ = true;
  thread_ = std::thread(&PilLink::run, this);
  return true;
}

void PilLink::stop()
{
  if (!running_.exchange(false)) {
    return;
  }
  const std::uint64_t one = 1;
  (void)!::write(event_fd_, &one, sizeof(one));  // wake the thread so it sees the flag
  if (thread_.joinable()) {
    thread_.join();
  }
}

void PilLink::submit(const PilRequest & request)
{
  // try_lock: the realtime loop never waits for the I/O thread.
  if (request_mutex_.try_lock()) {
    request_ = request;
    request_pending_ = true;
    request_mutex_.unlock();
    const std::uint64_t one = 1;
    (void)!::write(event_fd_, &one, sizeof(one));  // non-blocking eventfd
  }
}

bool PilLink::latest(PilSample & sample)
{
  if (!sample_mutex_.try_lock()) {
    return false;
  }
  sample = sample_;
  sample_mutex_.unlock();
  return true;
}

PilStats PilLink::stats() const
{
  PilStats s;
  s.sent = sent_;
  s.replies = replies_;
  s.timeouts = timeouts_;
  s.unexpected = unexpected_;
  s.crc_errors = crc_errors_;
  s.format_errors = format_errors_;
  s.failed = failed_;
  return s;
}

void PilLink::handle_reply(const pil::TorqueMsg & msg)
{
  if (!in_flight_ || msg.seq != in_flight_seq_) {
    ++unexpected_;  // answer to a State we already gave up on
    return;
  }
  in_flight_ = false;
  const double round_trip_us = static_cast<double>(now_ns() - sent_at_ns_) * 1e-3;
  std::lock_guard<std::mutex> lock(sample_mutex_);
  for (std::size_t i = 0; i < pil::kJoints; ++i) {
    sample_.tau[i] = msg.tau[i];
  }
  sample_.flags = msg.flags;
  sample_.compute_us = msg.compute_us;
  sample_.state_time = in_flight_time_;
  sample_.round_trip_us = round_trip_us;
  sample_.count = ++replies_;
}

void PilLink::run()
{
  std::uint8_t buffer[kReadChunk];
  std::uint8_t frame[pil::kMaxFrame];

  while (running_) {
    // Wait for: a reply byte, a new request, or the reply deadline.
    pollfd fds[2] = {{port_.fd(), POLLIN, 0}, {event_fd_, POLLIN, 0}};
    std::int64_t wait_ns = static_cast<std::int64_t>(kIdleWakeupMs) * 1000000;
    if (in_flight_) {
      const std::int64_t deadline = sent_at_ns_ + static_cast<std::int64_t>(reply_timeout_us_) *
        1000;
      wait_ns = std::max<std::int64_t>(0, deadline - now_ns());
    }
    // ppoll: nanosecond timeout (poll() only has milliseconds, too coarse for a 1 ms loop).
    const timespec timeout{static_cast<time_t>(wait_ns / 1000000000),
      static_cast<long>(wait_ns % 1000000000)};  // NOLINT(runtime/int): timespec field type
    const int ready = ::ppoll(fds, 2, &timeout, nullptr);
    if (ready < 0 && errno != EINTR) {
      failed_ = true;
      break;
    }

    if (fds[1].revents & POLLIN) {
      std::uint64_t counter;
      (void)!::read(event_fd_, &counter, sizeof(counter));  // reset the eventfd
    }
    if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      failed_ = true;  // e.g. USB cable pulled: the controller's timeout takes over
      break;
    }
    if (fds[0].revents & POLLIN) {
      const ssize_t n = port_.read_some(buffer, sizeof(buffer));
      if (n < 0) {
        failed_ = true;
        break;
      }
      for (ssize_t i = 0; i < n; ++i) {
        if (!parser_.push(buffer[i])) {
          continue;
        }
        pil::TorqueMsg msg;
        if (parser_.type() == static_cast<std::uint8_t>(pil::MsgType::kTorque) &&
          pil::decode(parser_.payload(), parser_.length(), msg))
        {
          handle_reply(msg);
        }
      }
      crc_errors_ = parser_.crc_errors();
      format_errors_ = parser_.format_errors();
    }

    if (in_flight_ &&
      now_ns() - sent_at_ns_ > static_cast<std::int64_t>(reply_timeout_us_) * 1000)
    {
      in_flight_ = false;
      ++timeouts_;
    }

    if (in_flight_) {
      continue;
    }
    PilRequest request;
    {
      std::lock_guard<std::mutex> lock(request_mutex_);
      if (!request_pending_) {
        continue;
      }
      request = request_;
      request_pending_ = false;
    }

    pil::StateMsg msg;
    msg.seq = ++seq_;
    // dt from simulation time, measured between the States the MCU actually receives.
    msg.dt = have_last_sent_ ? static_cast<float>(request.time - last_sent_time_) : 0.0F;
    for (std::size_t i = 0; i < pil::kJoints; ++i) {
      msg.q_ref[i] = static_cast<float>(request.q_ref[i]);
      msg.q_dot_ref[i] = static_cast<float>(request.q_dot_ref[i]);
      msg.q[i] = static_cast<float>(request.q[i]);
      msg.q_dot[i] = static_cast<float>(request.q_dot[i]);
    }
    const std::size_t length = pil::encode(msg, frame, sizeof(frame));
    sent_at_ns_ = now_ns();
    if (!port_.write_all(frame, length, kWriteTimeoutMs)) {
      failed_ = true;
      break;
    }
    ++sent_;
    in_flight_ = true;
    in_flight_seq_ = msg.seq;
    in_flight_time_ = request.time;
    have_last_sent_ = true;
    last_sent_time_ = request.time;
  }
}

}  // namespace arm_control
