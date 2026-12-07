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

#include "arm_control/serial_port.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace arm_control
{

namespace
{

speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: return B0;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & path, int baud, std::string & error)
{
  close();
  const speed_t speed = to_speed(baud);
  if (speed == B0) {
    error = "unsupported baud rate " + std::to_string(baud);
    return false;
  }
  // O_NOCTTY: the port must not become our controlling terminal (no signals from it).
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    error = path + ": " + std::strerror(errno);
    if (errno == EACCES) {
      error += " (is the user in the 'dialout' group?)";
    }
    return false;
  }

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error = std::string("tcgetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);                 // binary: no echo, no line editing, no translation
  tty.c_cflag |= CLOCAL | CREAD;   // ignore modem lines, enable receiver
  tty.c_cflag &= ~CRTSCTS;         // no hardware flow control
  tty.c_cc[VMIN] = 0;              // reads return immediately (we use poll() to wait)
  tty.c_cc[VTIME] = 0;
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error = std::string("tcsetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  flush_input();
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SerialPort::write_all(const std::uint8_t * data, std::size_t length, int timeout_ms)
{
  std::size_t written = 0;
  while (written < length) {
    const ssize_t n = ::write(fd_, data + written, length - written);
    if (n > 0) {
      written += static_cast<std::size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return false;
    }
    // Output buffer full: wait until the port can take more bytes.
    pollfd pfd{fd_, POLLOUT, 0};
    if (::poll(&pfd, 1, timeout_ms) <= 0) {
      return false;
    }
  }
  return true;
}

ssize_t SerialPort::read_some(std::uint8_t * buffer, std::size_t capacity)
{
  const ssize_t n = ::read(fd_, buffer, capacity);
  if (n < 0) {
    return (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) ? 0 : -1;
  }
  return n;
}

void SerialPort::flush_input()
{
  if (fd_ >= 0) {
    tcflush(fd_, TCIFLUSH);
  }
}

}  // namespace arm_control
