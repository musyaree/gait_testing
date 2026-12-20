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
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "hokou/config/walk_config.hpp"
#include "nlohmann/json.hpp"

using hokou::load_config_folder;
using hokou::parse_config;
using hokou::validate_config;
using hokou::WalkConfig;
using nlohmann::json;

namespace
{

bool has_error(const std::vector<std::string> & errors, const std::string & text)
{
  return std::any_of(errors.begin(), errors.end(), [&](const std::string & error) {
    return error.find(text) != std::string::npos;
  });
}

std::string make_folder(const std::string & name)
{
  const std::string path = testing::TempDir() + name + "/";
  std::filesystem::create_directories(path);
  return path;
}

void write_file(const std::string & path, const std::string & content)
{
  std::ofstream file(path);
  file << content;
}

}  // namespace

TEST(WalkConfig, DefaultsAreValid)
{
  EXPECT_TRUE(validate_config(WalkConfig()).empty());
}

TEST(WalkConfig, EmptyFilesKeepTheDefaults)
{
  const auto result = parse_config(json::object(), json::object(), WalkConfig());
  EXPECT_TRUE(result.is_valid());
  EXPECT_DOUBLE_EQ(result.config.posture.walk_com_height, 0.29);
}

TEST(WalkConfig, ReadsEverySection)
{
  const json kinematic = {
    {"robot", {{"urdf", "hiro_urdf/robot.urdf"}, {"max_joint_velocity", 4.0},
      {"stand_duration", 2.0}, {"stand_directly_within", 3.0}}},
    {"timing", {{"single_support_duration", 0.5}, {"single_support_timesteps", 12},
      {"double_support_ratio", 0.2}, {"startend_double_support_ratio", 1.0},
      {"replan_period", 0.2}, {"planned_steps", 6}}},
    {"posture", {{"walk_com_height", 0.28}, {"walk_foot_height", 0.04},
      {"walk_foot_rise_ratio", 0.3}, {"walk_trunk_pitch", 10.0}, {"initial_knee_bend", 60.0}}},
    {"feet", {{"feet_spacing", 0.11}, {"foot_length", 0.1}, {"foot_width", 0.04},
      {"zmp_margin", 0.02}, {"foot_zmp_target_x", 0.01}, {"foot_zmp_target_y", 0.0}}},
    {"joints", {{"offset", {{"left_knee", 5.0}}}, {"direction", {{"left_knee", -1}}},
      {"arms", {{"left_elbow", -40.0}}}}}};
  const json walking = {
    {"command", {{"reference_step_duration", 0.3}, {"max_forward_change", 0.01},
      {"max_lateral_change", 0.005}, {"max_turn_change", 5.0}}},
    {"limits", {{"max_forward", 0.05}, {"max_backward", 0.02}, {"max_lateral", 0.02},
      {"max_turn", 12.0}}},
    {"odometry", {{"forward", 0.6}, {"backward", 0.7}, {"left", 0.8}, {"right", 0.9}}}};

  const auto result = parse_config(walking, kinematic, WalkConfig());
  ASSERT_TRUE(result.is_valid()) << result.errors.front();

  const auto & config = result.config;
  EXPECT_EQ(config.robot.urdf_path, "hiro_urdf/robot.urdf");
  EXPECT_DOUBLE_EQ(config.robot.max_joint_velocity, 4.0);
  EXPECT_DOUBLE_EQ(config.robot.stand_duration, 2.0);
  EXPECT_DOUBLE_EQ(config.robot.stand_directly_within.degree(), 3.0);
  EXPECT_EQ(config.timing.single_support_timesteps, 12);
  EXPECT_EQ(config.timing.planned_steps, 6);
  EXPECT_NEAR(config.timing.step_duration(), 0.6, 1e-12);
  EXPECT_DOUBLE_EQ(config.posture.walk_trunk_pitch.degree(), 10.0);
  EXPECT_DOUBLE_EQ(config.posture.initial_knee_bend.degree(), 60.0);
  EXPECT_DOUBLE_EQ(config.feet.foot_zmp_target_x, 0.01);
  EXPECT_DOUBLE_EQ(config.joints.offset.at("left_knee").degree(), 5.0);
  EXPECT_DOUBLE_EQ(config.joints.direction.at("left_knee"), -1.0);
  EXPECT_DOUBLE_EQ(config.joints.arms.at("left_elbow").degree(), -40.0);
  EXPECT_DOUBLE_EQ(config.command.max_turn_change.degree(), 5.0);
  EXPECT_DOUBLE_EQ(config.limits.max_turn.degree(), 12.0);
  EXPECT_DOUBLE_EQ(config.odometry.right, 0.9);
}

TEST(WalkConfig, WrongTypeIsAnErrorAndOtherKeysStillLoad)
{
  const json kinematic = {
    {"posture", {{"walk_com_height", "high"}, {"walk_foot_height", 0.04}}}};

  const auto result = parse_config(json::object(), kinematic, WalkConfig());
  EXPECT_FALSE(result.is_valid());
  EXPECT_TRUE(has_error(result.errors, "posture.walk_com_height"));
  EXPECT_DOUBLE_EQ(result.config.posture.walk_foot_height, 0.04);
}

TEST(WalkConfig, NonObjectSectionsAreErrors)
{
  EXPECT_TRUE(has_error(
    parse_config(json::object(), json{{"timing", 3}}, WalkConfig()).errors, "`timing`"));
  EXPECT_TRUE(has_error(
    parse_config(json::array(), json::object(), WalkConfig()).errors, "walking.json: root"));
}

TEST(WalkConfig, RejectsValuesOutsideTheirRange)
{
  WalkConfig config;
  config.robot.urdf_path = "";
  config.robot.max_joint_velocity = 7.0;
  config.robot.stand_duration = 0.0;
  config.robot.stand_directly_within = keisan::make_degree(-1.0);
  config.timing.single_support_duration = 0.0;
  config.timing.single_support_timesteps = 2;
  config.timing.double_support_ratio = -0.1;
  config.timing.startend_double_support_ratio = -1.0;
  config.timing.replan_period = 0.001;
  config.timing.planned_steps = 1;
  config.posture.walk_com_height = 0.32;
  config.posture.walk_foot_height = 0.0;
  config.posture.walk_foot_rise_ratio = 0.5;
  config.posture.initial_knee_bend = keisan::make_degree(0.0);
  config.feet.foot_length = 0.0;
  config.feet.foot_width = 0.2;
  config.feet.zmp_margin = -0.01;
  config.command.reference_step_duration = 0.0;
  config.command.max_forward_change = 0.0;
  config.command.max_lateral_change = 0.0;
  config.command.max_turn_change = keisan::make_degree(0.0);
  config.limits.max_forward = -0.1;
  config.limits.max_backward = -0.1;
  config.limits.max_lateral = -0.1;
  config.limits.max_turn = keisan::make_degree(-1.0);
  config.odometry.left = 0.0;

  const auto errors = validate_config(config);
  for (const std::string key : {
      "robot.urdf", "robot.max_joint_velocity", "robot.stand_duration",
      "robot.stand_directly_within",
      "timing.single_support_duration",
      "timing.single_support_timesteps", "timing.double_support_ratio",
      "timing.startend_double_support_ratio", "timing.replan_period", "timing.planned_steps",
      "posture.walk_com_height", "posture.walk_foot_height", "posture.walk_foot_rise_ratio",
      "posture.initial_knee_bend", "feet.foot_length", "feet.foot_width", "feet.zmp_margin",
      "command.reference_step_duration", "command.max_forward_change",
      "command.max_lateral_change", "command.max_turn_change", "limits.max_forward",
      "limits.max_backward", "limits.max_lateral", "limits.max_turn", "odometry"})
  {
    EXPECT_TRUE(has_error(errors, key)) << key;
  }
}

TEST(WalkConfig, RejectsUnknownJointsAndBadDirections)
{
  WalkConfig config;
  config.joints.offset["left_toe"] = keisan::make_degree(1.0);
  config.joints.direction["left_knee"] = 2.0;
  config.joints.arms["tail"] = keisan::make_degree(0.0);

  const auto errors = validate_config(config);
  EXPECT_TRUE(has_error(errors, "joints.offset: unknown joint `left_toe`"));
  EXPECT_TRUE(has_error(errors, "joints.direction: `left_knee` must be 1 or -1"));
  EXPECT_TRUE(has_error(errors, "joints.arms: unknown joint `tail`"));
}

TEST(WalkConfig, LoadsAFolder)
{
  const auto path = make_folder("hokou_valid");
  write_file(path + "walking.json", R"({"limits": {"max_forward": 0.05}})");
  write_file(path + "kinematic.json", R"({"posture": {"walk_com_height": 0.27}})");

  const auto result = load_config_folder(path);
  ASSERT_TRUE(result.is_valid());
  EXPECT_DOUBLE_EQ(result.config.limits.max_forward, 0.05);
  EXPECT_DOUBLE_EQ(result.config.posture.walk_com_height, 0.27);
}

TEST(WalkConfig, MissingFilesAreErrors)
{
  const auto result = load_config_folder(make_folder("hokou_empty"));
  EXPECT_TRUE(has_error(result.errors, "walking.json"));
  EXPECT_TRUE(has_error(result.errors, "kinematic.json"));
}

TEST(WalkConfig, BrokenJsonIsAnError)
{
  const auto path = make_folder("hokou_broken");
  write_file(path + "walking.json", "{ not json");
  write_file(path + "kinematic.json", "{}");

  EXPECT_TRUE(has_error(load_config_folder(path).errors, "invalid JSON"));
}
