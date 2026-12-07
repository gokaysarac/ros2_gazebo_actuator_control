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

#ifndef ACTUATOR_MODELS__FACTORY_HPP_
#define ACTUATOR_MODELS__FACTORY_HPP_

#include <memory>
#include <string>
#include <vector>

#include "actuator_models/actuator_model.hpp"

namespace actuator_models
{

/// Model type names: "ideal", "dc_gearmotor", "series_elastic", "pneumatic_muscle".
const std::vector<std::string> & available_types();

/// Parameter names a model type needs (empty for "ideal"). False for an unknown type.
bool parameter_names(const std::string & type, std::vector<std::string> & names);

/// Create a model. Returns nullptr and fills `error` if the type or parameters are invalid.
std::unique_ptr<ActuatorModel> create(
  const std::string & type, const ParameterMap & params, std::string & error);

}  // namespace actuator_models

#endif  // ACTUATOR_MODELS__FACTORY_HPP_
