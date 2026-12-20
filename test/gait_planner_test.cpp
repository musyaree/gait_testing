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

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "hokou/gait/gait_planner.hpp"
#include "hokou/process/walk_types.hpp"
#include "siber_config.hpp"

using hokou::GaitPlanner;
using hokou::ModelAngles;
using hokou::WalkConfig;

namespace
{


double degree(const keisan::Angle<double> & angle) { return angle.degree(); }

keisan::Angle<double> max_difference(const ModelAngles & a, const ModelAngles & b)
{
  double result = 0.0;
  for (const auto & joint : a) {
    result = std::max(result, std::fabs((joint.second - b.at(joint.first)).radian()));
  }
  return keisan::make_radian(result);
}

}  // namespace

TEST(GaitPlannerStand, KneesAreBentTheRightWay)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const auto joints = planner.next_tick().joints;
  EXPECT_LT(degree(joints.at("left_knee")), -5.0);
  EXPECT_GT(degree(joints.at("right_knee")), 5.0);
}

TEST(GaitPlannerStand, ComSitsOverTheFeetAtTheRequestedHeight)
{
  const auto config = siber_config();
  GaitPlanner planner(config, ROBOT_MODEL_DIRECTORY);
  planner.next_tick();
  const auto measure = planner.measure_stand();

  EXPECT_LT(std::fabs(measure.com_forward), config.feet.foot_length / 2.0);
  EXPECT_LT(std::fabs(measure.com_lateral), config.feet.foot_width / 2.0);
  EXPECT_NEAR(measure.com_height, config.posture.walk_com_height, 0.005);
  EXPECT_LT(measure.max_foot_error, 0.001);
}

TEST(GaitPlannerStand, TrunkPitchIsReached)
{
  const auto config = siber_config();
  GaitPlanner planner(config, ROBOT_MODEL_DIRECTORY);
  planner.next_tick();
  const auto measure = planner.measure_stand();
  std::cout << "trunk pitch requested " << config.posture.walk_trunk_pitch.degree()
            << " reached " << measure.trunk_pitch.degree() << std::endl;
  EXPECT_NEAR(measure.trunk_pitch.degree(), config.posture.walk_trunk_pitch.degree(), 1.0);
}

TEST(GaitPlannerStand, ArmsHoldTheirConfiguredAngles)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const auto joints = planner.next_tick().joints;
  EXPECT_NEAR(degree(joints.at("left_elbow")), -40.0, 0.5);
  EXPECT_NEAR(degree(joints.at("right_shoulder_roll")), -10.0, 0.5);
}

TEST(GaitPlannerStand, UnconfiguredUpperBodyJointsStayAtZero)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const auto joints = planner.next_tick().joints;
  EXPECT_NEAR(degree(joints.at("left_shoulder_pitch")), 0.0, 0.5);
  EXPECT_NEAR(degree(joints.at("neck_pitch")), 0.0, 0.5);
  EXPECT_NEAR(degree(joints.at("neck_yaw")), 0.0, 0.5);
}

TEST(GaitPlannerStand, SamePoseOnEveryStart)
{
  GaitPlanner first(siber_config(), ROBOT_MODEL_DIRECTORY);
  GaitPlanner second(siber_config(), ROBOT_MODEL_DIRECTORY);
  EXPECT_LT(degree(max_difference(first.next_tick().joints, second.next_tick().joints)), 0.5);
}

TEST(GaitPlannerStand, HoldingTheStandDoesNotDrift)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const auto start = planner.next_tick().joints;

  auto previous = start;
  double max_tick_change = 0.0;
  for (int tick = 0; tick < 1000; ++tick) {
    const auto joints = planner.next_tick().joints;
    max_tick_change = std::max(max_tick_change, max_difference(previous, joints).radian());
    previous = joints;
  }

  EXPECT_LT(degree(max_difference(start, previous)), 0.01);
  EXPECT_LT(max_tick_change, siber_config().robot.max_joint_velocity * hokou::CONTROL_PERIOD);
}

TEST(GaitPlannerStand, KneeChangesSmoothlyWithComHeight)
{
  double previous_knee = 0.0;
  bool has_previous = false;
  for (int index = 0; index <= 13; ++index) {
    auto config = siber_config();
    config.posture.walk_com_height = 0.24 + 0.005 * index;

    GaitPlanner planner(config, ROBOT_MODEL_DIRECTORY);
    const auto joints = planner.next_tick().joints;
    const double knee = degree(joints.at("left_knee"));

    if (has_previous) {
      // a higher com straightens the knee a little, never with a jump
      EXPECT_GT(knee, previous_knee) << config.posture.walk_com_height;
      EXPECT_LT(knee - previous_knee, 10.0) << config.posture.walk_com_height;
    }
    previous_knee = knee;
    has_previous = true;
  }
}

TEST(GaitPlannerStand, MissingUrdfThrows)
{
  auto config = siber_config();
  config.robot.urdf_path = "missing_urdf/robot.urdf";
  EXPECT_THROW(GaitPlanner(config, ROBOT_MODEL_DIRECTORY), std::runtime_error);
}
