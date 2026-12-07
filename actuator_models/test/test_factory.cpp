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

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "actuator_models/factory.hpp"
#include "test_params.hpp"

TEST(Factory, CreatesEveryAvailableType)
{
  const actuator_models::ParameterMap maps[] = {
    {}, test_params::dc_gearmotor(), test_params::series_elastic(),
    test_params::pneumatic_muscle()};
  const auto & types = actuator_models::available_types();
  ASSERT_EQ(types.size(), 4u);
  for (std::size_t i = 0; i < types.size(); ++i) {
    std::string error;
    auto model = actuator_models::create(types[i], maps[i], error);
    ASSERT_NE(model, nullptr) << types[i] << ": " << error;
    EXPECT_EQ(std::string(model->type()), types[i]);
  }
}

TEST(Factory, ParameterNamesMatchModels)
{
  std::vector<std::string> names;
  EXPECT_TRUE(actuator_models::parameter_names("ideal", names));
  EXPECT_TRUE(names.empty());
  EXPECT_TRUE(actuator_models::parameter_names("pneumatic_muscle", names));
  EXPECT_EQ(names.size(), test_params::pneumatic_muscle().size());
  EXPECT_FALSE(actuator_models::parameter_names("hydraulic", names));
}

TEST(Factory, UnknownTypeAndMissingParametersFail)
{
  std::string error;
  EXPECT_EQ(actuator_models::create("hydraulic", {}, error), nullptr);
  EXPECT_NE(error.find("hydraulic"), std::string::npos);
  EXPECT_EQ(actuator_models::create("series_elastic", {}, error), nullptr);
  EXPECT_NE(error.find("spring_stiffness"), std::string::npos);
}

TEST(IdealActuator, PassesTorqueThrough)
{
  std::string error;
  auto model = actuator_models::create("ideal", {}, error);
  ASSERT_NE(model, nullptr);
  EXPECT_DOUBLE_EQ(model->update(12.3, 0.4, 1.0, 0.001), 12.3);
}
