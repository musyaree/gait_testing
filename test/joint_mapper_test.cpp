// Copyright (c) 2026 Ichiro ITS
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


#include <gtest/gtest.h>

#include <cmath>

#include "hokou/process/joint_mapper.hpp"
#include "tachimawari/joint/model/joint_id.hpp"

using hokou::JointMapper;
using hokou::JointsConfig;
using hokou::ModelRadians;
using hokou::ServoDegrees;
using tachimawari::joint::JointId;

namespace
{

uint8_t id_of(const std::string & name) { return JointId::by_name.at(name); }

JointsConfig make_config()
{
  JointsConfig config;
  config.offset["left_knee"] = keisan::make_degree(10.0);
  config.direction["left_knee"] = -1.0;
  config.arms["left_elbow"] = keisan::make_degree(-50.0);
  return config;
}

}  // namespace

TEST(JointMapper, AppliesDirectionAndOffset)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({{"left_knee", M_PI / 2.0}});
  EXPECT_NEAR(servos.at(id_of("left_knee")), -80.0, 1e-9);
}

TEST(JointMapper, MissingConfigMeansNoOffsetAndPositiveDirection)
{
  const JointMapper mapper(JointsConfig{});
  const auto servos = mapper.to_servo({{"right_knee", M_PI / 4.0}});
  EXPECT_NEAR(servos.at(id_of("right_knee")), 45.0, 1e-9);
}

TEST(JointMapper, ArmsTakeTheirConfiguredAngle)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({{"left_elbow", 1.0}});
  EXPECT_NEAR(servos.at(id_of("left_elbow")), -50.0, 1e-9);
}

TEST(JointMapper, ArmsAreSentEvenWhenTheModelHasNoArm)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({});
  EXPECT_EQ(servos.count(id_of("left_elbow")), 1u);
}

TEST(JointMapper, SkipsJointsUnknownToTachimawari)
{
  const JointMapper mapper(JointsConfig{});
  EXPECT_TRUE(mapper.to_servo({{"camera_tilt", 0.3}}).empty());
  EXPECT_TRUE(mapper.to_model({{200, 10.0}}).empty());
}

TEST(JointMapper, ToModelInvertsToServo)
{
  const JointMapper mapper(make_config());
  const ModelRadians model{{"left_knee", -1.1}, {"right_hip_pitch", 0.4}};
  const auto round_trip = mapper.to_model(mapper.to_servo(model));
  EXPECT_NEAR(round_trip.at("left_knee"), -1.1, 1e-12);
  EXPECT_NEAR(round_trip.at("right_hip_pitch"), 0.4, 1e-12);
}

TEST(JointMapper, LimitRateClampsLargeChanges)
{
  const ServoDegrees previous{{1, 0.0}, {2, 10.0}};
  const ServoDegrees target{{1, 1.0}, {2, 20.0}};
  const auto limited = JointMapper::limit_rate(previous, target, 2.0);
  EXPECT_DOUBLE_EQ(limited.servos.at(1), 1.0);
  EXPECT_DOUBLE_EQ(limited.servos.at(2), 12.0);
  EXPECT_TRUE(limited.is_limited);
}

TEST(JointMapper, LimitRatePassesIdsWithoutHistory)
{
  const auto limited = JointMapper::limit_rate({}, {{3, 45.0}}, 2.0);
  EXPECT_DOUBLE_EQ(limited.servos.at(3), 45.0);
  EXPECT_FALSE(limited.is_limited);
}
