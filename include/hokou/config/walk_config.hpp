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

#include "keisan/angle/angle.hpp"
#include "nlohmann/json.hpp"

namespace hokou
{

// lengths are in meter and angles in degree

struct RobotConfig
{
  // relative to the robot_model package, or absolute
  std::string urdf_path = "siber_urdf/robot.urdf";
  // radian per second, the urdf limit is faster than the servos can follow
  double max_joint_velocity = 5.0;
  // seconds to ease to the stand pose, at start and after an action
  double stand_duration = 1.0;
  // a stand closer than this is sent at once instead of eased, zero always eases
  keisan::Angle<double> stand_directly_within = keisan::make_degree(5.0);
};

struct TimingConfig
{
  double single_support_duration = 0.30;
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
  // picks the bent knee solution of the stand pose
  keisan::Angle<double> initial_knee_bend = keisan::make_degree(55.0);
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
  // the gait does not move the arms, they hold these angles
  std::map<std::string, keisan::Angle<double>> arms;
};

struct CommandConfig
{
  // step duration at which one step is twice the commanded amplitude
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

struct OdometryConfig
{
  double forward = 1.0;
  double backward = 1.0;
  double left = 1.0;
  double right = 1.0;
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
  OdometryConfig odometry;
};

struct ConfigResult
{
  WalkConfig config;
  std::vector<std::string> errors;

  bool is_valid() const;
};

// missing keys keep the default, wrong types and invalid values become errors
ConfigResult parse_config(
  const nlohmann::json & walking, const nlohmann::json & kinematic, const WalkConfig & defaults);

std::vector<std::string> validate_config(const WalkConfig & config);

// the path must end with a slash
ConfigResult load_config_folder(const std::string & path);

}  // namespace hokou

#endif  // HOKOU__CONFIG__WALK_CONFIG_HPP_
