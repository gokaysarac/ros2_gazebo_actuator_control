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

#ifndef ACTUATOR_MODELS__IDEAL_ACTUATOR_HPP_
#define ACTUATOR_MODELS__IDEAL_ACTUATOR_HPP_

#include "actuator_models/actuator_model.hpp"

namespace actuator_models
{

/// Perfect torque source: the joint gets exactly the commanded torque. Baseline for comparison.
class IdealActuator : public ActuatorModel
{
public:
  const char * type() const override {return "ideal";}
  void reset(double, double, double joint_torque) override {torque_ = joint_torque;}
  double update(double torque_command, double, double, double) override
  {
    torque_ = torque_command;
    return torque_;
  }
  double aux(int index) const override {return index == 0 ? torque_ : 0.0;}
  const char * aux_name(int index) const override {return index == 0 ? "torque_Nm" : "unused";}

private:
  double torque_{0.0};
};

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__IDEAL_ACTUATOR_HPP_
