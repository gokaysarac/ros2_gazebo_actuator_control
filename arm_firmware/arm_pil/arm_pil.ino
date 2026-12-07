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

// Processor-in-the-loop firmware for the ROBOTIS OpenRB-150 (SAMD21, Cortex-M0+, 48 MHz).
//
// The MCU runs the arm's control law (PID + gravity feedforward, the same C++ classes as
// the PC controller); Gazebo on the PC is the plant:
//
//   PC: joint states --State frame--> MCU: ArmControlLaw --Torque frame--> PC: actuator model
//
// All the logic is in PilDevice (arm_control/src/pil_device.cpp); this file only connects
// it to the USB serial port, the microsecond timer and the LED.
// Build and upload: arm_firmware/build.sh --upload

#include <Arduino.h>

#include "arm_control/pil_device.hpp"

// ---- Configuration -------------------------------------------------------------------
// No State for this long [us] -> integrators reset (simulation stopped or restarted).
static const uint32_t STATE_TIMEOUT_US = 100000;
// Native USB CDC: the baud rate is ignored (always USB full speed, 12 Mbit/s).
static const uint32_t SERIAL_BAUD = 1000000;
// --------------------------------------------------------------------------------------

static void write_bytes(void *, const uint8_t * data, size_t length)
{
  // One write call per frame: it leaves as one USB packet (frames are < 64 bytes).
  Serial.write(data, length);
}

static uint32_t micros_now()
{
  return micros();
}

static arm_control::pil::PilDevice device(&write_bytes, nullptr, &micros_now, STATE_TIMEOUT_US);

void setup()
{
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  Serial.begin(SERIAL_BAUD);
}

void loop()
{
  // Handle every byte that has arrived; a complete State frame is answered immediately.
  int available = Serial.available();
  while (available-- > 0) {
    device.receive(static_cast<uint8_t>(Serial.read()));
  }
  device.poll();
  // LED on while the PC is sending states (controller running on the MCU).
  digitalWrite(LED_BUILTIN, device.active() ? HIGH : LOW);
}
