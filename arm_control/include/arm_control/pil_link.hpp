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

#ifndef ARM_CONTROL__PIL_LINK_HPP_
#define ARM_CONTROL__PIL_LINK_HPP_

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "arm_control/pil_protocol.hpp"
#include "arm_control/serial_port.hpp"

namespace arm_control
{

/// One control-loop sample sent to the MCU.
struct PilRequest
{
  double q_ref[pil::kJoints]{};
  double q_dot_ref[pil::kJoints]{};
  double q[pil::kJoints]{};
  double q_dot[pil::kJoints]{};
  double time{0.0};  ///< simulation time of the measurement [s]
};

/// The newest torque received from the MCU.
struct PilSample
{
  double tau[pil::kJoints]{};   ///< [N*m]
  std::uint8_t flags{0};
  std::uint16_t compute_us{0};  ///< MCU time for the control law [us]
  double state_time{0.0};       ///< simulation time of the State this torque answers [s]
  double round_trip_us{0.0};    ///< wall-clock time from sending the State to the reply [us]
  std::uint64_t count{0};       ///< number of replies so far (0: none yet)
};

struct PilStats
{
  std::uint64_t sent{0};        ///< State frames sent
  std::uint64_t replies{0};     ///< matching Torque frames received
  std::uint64_t timeouts{0};    ///< States without a reply in time
  std::uint64_t unexpected{0};  ///< late or unknown replies
  std::uint32_t crc_errors{0};
  std::uint32_t format_errors{0};
  bool failed{false};           ///< port error (e.g. board unplugged)
};

/**
 * PC side of the processor-in-the-loop link.
 *
 * The 1 kHz control loop must never block on a serial port, so the serial I/O runs in its
 * own thread:
 *
 *   update() --submit(state)--> [latest-state slot] --> I/O thread --State--> MCU
 *   update() <--latest()------- [latest-sample slot] <-- I/O thread <-Torque-- MCU
 *
 * - Both slots hold only the newest value; the realtime side uses try_lock and never waits.
 *   (If the slot is busy it skips one cycle, which is fine at 1 kHz.)
 * - At most one State is "in flight": the next one is sent only after the reply (or a
 *   timeout). Sending every cycle regardless would fill the USB/OS buffers whenever the
 *   MCU is slower than 1 kHz, and the delay would grow without bound. With one request
 *   in flight the delay stays at one round trip and the MCU loop runs as fast as it can.
 * - dt in each State is the simulation time since the previous *sent* State, so the MCU's
 *   integrator stays correct when it runs slower than the PC loop.
 */
class PilLink
{
public:
  PilLink();
  ~PilLink();
  PilLink(const PilLink &) = delete;
  PilLink & operator=(const PilLink &) = delete;

  bool open(const std::string & port, int baud, std::string & error);

  /// Send the configuration and wait for the acknowledgement (only while stopped).
  /// Also resets the MCU's integrators.
  bool configure(const pil::ConfigMsg & config, int timeout_ms, std::string & error);

  /// Start the I/O thread. `reply_timeout_us`: give up waiting for a reply after this.
  bool start(int reply_timeout_us, std::string & error);
  void stop();
  bool running() const {return running_.load();}

  /// Realtime-safe (no blocking, no allocation).
  void submit(const PilRequest & request);
  /// Realtime-safe. Returns false if the slot is busy right now; `sample` is unchanged then.
  bool latest(PilSample & sample);

  PilStats stats() const;

private:
  void run();
  void handle_reply(const pil::TorqueMsg & msg);

  SerialPort port_;
  int event_fd_{-1};  // wakes the I/O thread when a new request is submitted
  std::thread thread_;
  std::atomic<bool> running_{false};
  int reply_timeout_us_{0};

  std::mutex request_mutex_;
  PilRequest request_;
  bool request_pending_{false};

  std::mutex sample_mutex_;
  PilSample sample_;

  // Owned by the I/O thread.
  pil::Parser parser_;
  std::uint16_t seq_{0};
  bool in_flight_{false};
  std::uint16_t in_flight_seq_{0};
  double in_flight_time_{0.0};
  std::int64_t sent_at_ns_{0};
  bool have_last_sent_{false};
  double last_sent_time_{0.0};

  std::atomic<std::uint64_t> sent_{0};
  std::atomic<std::uint64_t> replies_{0};
  std::atomic<std::uint64_t> timeouts_{0};
  std::atomic<std::uint64_t> unexpected_{0};
  std::atomic<std::uint32_t> crc_errors_{0};
  std::atomic<std::uint32_t> format_errors_{0};
  std::atomic<bool> failed_{false};
};

}  // namespace arm_control

#endif  // ARM_CONTROL__PIL_LINK_HPP_
