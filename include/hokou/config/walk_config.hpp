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

#ifndef HOKOU__CONFIG__WALK_CONFIG_HPP_
#define HOKOU__CONFIG__WALK_CONFIG_HPP_

#include <map>
#include <string>
#include <vector>

#include "hokou/process/conversion.hpp"
#include "keisan/angle/angle.hpp"
#include "nlohmann/json.hpp"

namespace hokou
{

// Lengths are in meter and angles in degree in the JSON files

struct RobotConfig
{
  // Relative to the robot_model share directory, or absolute
  std::string urdf = "siber_urdf/robot.urdf";
  // Radian per second, overrides the URDF limit which is above the servo speed
  double max_joint_velocity = 5.0;
};

struct TimingConfig
{
  double single_support_duration = 0.40;
  int single_support_timesteps = 10;
  double double_support_ratio = 0.0;
  double startend_double_support_ratio = 1.5;
  double replan_period = 0.1;
  int planned_steps = 4;

  double step_duration() const;
};

struct PostureConfig
{
  double walk_com_height = 0.29;
  double walk_foot_height = 0.03;
  double walk_foot_rise_ratio = 0.2;
  keisan::Angle<double> walk_trunk_pitch = keisan::make_degree(8.0);
  // Knee bend of the IK seed, picks the bent knee branch of the stand pose
  keisan::Angle<double> stand_knee = keisan::make_degree(55.0);
};

struct FeetConfig
{
  double feet_spacing = 0.10;
  double foot_length = 0.12;
  double foot_width = 0.046;
  double zmp_margin = 0.01;
  double foot_zmp_target_x = 0.0;
  double foot_zmp_target_y = 0.005;
};

struct JointsConfig
{
  std::map<std::string, keisan::Angle<double>> offset;
  std::map<std::string, double> direction;
  // Arms are not driven by the model and hold these model angles
  std::map<std::string, keisan::Angle<double>> arms;
};

struct CommandConfig
{
  // Half the aruku period, so a command keeps the speed it had under aruku
  double reference_step_duration = 0.295;
  double max_forward_change = 0.02;
  double max_lateral_change = 0.01;
  keisan::Angle<double> max_turn_change = keisan::make_degree(10.0);
};

struct LimitsConfig
{
  double max_forward = 0.06;
  double max_backward = 0.03;
  double max_lateral = 0.03;
  keisan::Angle<double> max_turn = keisan::make_degree(17.0);
};

struct WalkConfig
{
  RobotConfig robot;
  TimingConfig timing;
  PostureConfig posture;
  FeetConfig feet;
  JointsConfig joints;
  CommandConfig command;
  LimitsConfig limits;
  OdometryCoefficients odometry;
};

struct ConfigResult
{
  WalkConfig config;
  std::vector<std::string> errors;

  bool is_valid() const;
};

// Missing keys keep the value from defaults, wrong types and invalid values become errors
ConfigResult parse_config(
  const nlohmann::json & walking, const nlohmann::json & kinematic, const WalkConfig & defaults);

std::vector<std::string> validate_config(const WalkConfig & config);

// Reads walking.json and kinematic.json from a folder path that ends with a slash
ConfigResult load_config_folder(const std::string & path);

}  // namespace hokou

#endif  // HOKOU__CONFIG__WALK_CONFIG_HPP_
