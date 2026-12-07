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

#ifndef TEST_PARAMS_HPP_
#define TEST_PARAMS_HPP_

// Shoulder actuator parameters, identical to arm_control/config/controllers.yaml.

#include "actuator_models/actuator_model.hpp"

namespace test_params
{

inline actuator_models::ParameterMap motor_drive()
{
  return {
    {"torque_constant", 0.05}, {"gear_ratio", 100.0}, {"gear_efficiency", 0.8},
    {"winding_resistance", 0.5}, {"supply_voltage", 24.0}, {"current_limit", 10.0}};
}

inline actuator_models::ParameterMap dc_gearmotor()
{
  auto m = motor_drive();
  m["current_time_constant"] = 0.002;
  m["coulomb_friction"] = 0.5;
  m["viscous_friction"] = 0.2;
  m["friction_velocity_eps"] = 0.01;
  return m;
}

inline actuator_models::ParameterMap series_elastic()
{
  auto m = motor_drive();
  m["spring_stiffness"] = 300.0;
  m["spring_damping"] = 1.0;
  m["motor_inertia"] = 0.05;
  m["motor_damping"] = 0.5;
  m["torque_kp"] = 2.0;
  m["torque_ki"] = 60.0;
  m["active_damping"] = 8.0;
  m["substeps"] = 10.0;
  return m;
}

inline actuator_models::ParameterMap pneumatic_muscle()
{
  return {
    {"muscle_radius", 0.01}, {"braid_angle", 0.349}, {"contraction_factor", 1.25},
    {"rest_length", 0.45}, {"initial_contraction", 0.12}, {"pulley_radius", 0.025},
    {"max_pressure", 600e3}, {"cocontraction_pressure", 150e3},
    {"pressure_time_constant", 0.04}, {"joint_damping", 0.3}};
}

}  // namespace test_params

#endif  // TEST_PARAMS_HPP_
