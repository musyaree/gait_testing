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

#include <string>

#include "hokou/process/joint_mapper.hpp"
#include "tachimawari/joint/model/joint_id.hpp"

using hokou::JointMapper;
using hokou::JointsConfig;
using hokou::ModelAngles;
using hokou::ServoAngles;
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
  const auto servos = mapper.to_servo({{"left_knee", keisan::make_degree(90.0)}});
  EXPECT_NEAR(servos.at(id_of("left_knee")).degree(), -80.0, 1e-9);
}

TEST(JointMapper, NegativeDirectionFlipsTheSign)
{
  JointsConfig config;
  config.direction["right_knee"] = -1.0;
  const JointMapper mapper(config);
  const auto servos = mapper.to_servo({{"right_knee", keisan::make_degree(90.0)}});
  EXPECT_NEAR(servos.at(id_of("right_knee")).degree(), -90.0, 1e-9);
}

TEST(JointMapper, ZeroModelAngleGivesTheOffset)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({{"left_knee", keisan::make_radian(0.0)}});
  EXPECT_NEAR(servos.at(id_of("left_knee")).degree(), 10.0, 1e-9);
}

TEST(JointMapper, MissingConfigMeansNoOffsetAndPositiveDirection)
{
  const JointMapper mapper(JointsConfig{});
  const auto servos = mapper.to_servo({{"right_knee", keisan::make_degree(45.0)}});
  EXPECT_NEAR(servos.at(id_of("right_knee")).degree(), 45.0, 1e-9);
}

TEST(JointMapper, ArmsTakeTheirConfiguredAngle)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({{"left_elbow", keisan::make_radian(1.0)}});
  EXPECT_NEAR(servos.at(id_of("left_elbow")).degree(), -50.0, 1e-9);
}

TEST(JointMapper, ArmsAreSentEvenWhenTheModelHasNoArm)
{
  const JointMapper mapper(make_config());
  const auto servos = mapper.to_servo({});
  EXPECT_EQ(servos.count(id_of("left_elbow")), 1u);
}

TEST(JointMapper, SkipsJointsWithoutServoId)
{
  const JointMapper mapper(JointsConfig{});
  EXPECT_TRUE(mapper.to_servo({{"camera_tilt", keisan::make_radian(0.3)}}).empty());
}

TEST(JointMapper, SkipsTheHead)
{
  const JointMapper mapper(JointsConfig{});
  ModelAngles head;
  for (const auto id : JointId::head_ids) {
    head[JointId::by_id.at(id)] = keisan::make_degree(10.0);
  }

  EXPECT_EQ(head.size(), JointId::head_ids.size());
  EXPECT_TRUE(mapper.to_servo(head).empty());
}
