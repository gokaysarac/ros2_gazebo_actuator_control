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

#include "actuator_models/factory.hpp"

#include <memory>
#include <string>
#include <vector>

#include "actuator_models/dc_gearmotor.hpp"
#include "actuator_models/ideal_actuator.hpp"
#include "actuator_models/pneumatic_muscle_pair.hpp"
#include "actuator_models/series_elastic_actuator.hpp"

namespace actuator_models
{

const std::vector<std::string> & available_types()
{
  static const std::vector<std::string> types = {
    "ideal", "dc_gearmotor", "series_elastic", "pneumatic_muscle"};
  return types;
}

bool parameter_names(const std::string & type, std::vector<std::string> & names)
{
  if (type == "ideal") {
    names.clear();
  } else if (type == "dc_gearmotor") {
    names = DcGearmotor::parameter_names();
  } else if (type == "series_elastic") {
    names = SeriesElasticActuator::parameter_names();
  } else if (type == "pneumatic_muscle") {
    names = PneumaticMusclePair::parameter_names();
  } else {
    return false;
  }
  return true;
}

std::unique_ptr<ActuatorModel> create(
  const std::string & type, const ParameterMap & params, std::string & error)
{
  if (type == "ideal") {
    return std::make_unique<IdealActuator>();
  }
  if (type == "dc_gearmotor") {
    DcGearmotor::Params p;
    if (!DcGearmotor::params_from_map(params, p, error)) {
      return nullptr;
    }
    return std::make_unique<DcGearmotor>(p);
  }
  if (type == "series_elastic") {
    SeriesElasticActuator::Params p;
    if (!SeriesElasticActuator::params_from_map(params, p, error)) {
      return nullptr;
    }
    return std::make_unique<SeriesElasticActuator>(p);
  }
  if (type == "pneumatic_muscle") {
    PneumaticMusclePair::Params p;
    if (!PneumaticMusclePair::params_from_map(params, p, error)) {
      return nullptr;
    }
    return std::make_unique<PneumaticMusclePair>(p);
  }
  error = "unknown actuator model type '" + type + "'";
  return nullptr;
}

}  // namespace actuator_models
