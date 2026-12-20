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

#include "hokou/config/walk_config.hpp"

#include <exception>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "hokou/process/walk_types.hpp"
#include "jitsuyo/config.hpp"
#include "nlohmann/json.hpp"
#include "tachimawari/joint/model/joint_id.hpp"

namespace hokou
{

namespace
{

constexpr double MIN_COM_HEIGHT = 0.22;
// above this the leg ik jumps between knee solutions
constexpr double MAX_COM_HEIGHT = 0.305;
// joint velocity limit in the urdf
constexpr double MAX_URDF_JOINT_VELOCITY = 6.8;
constexpr double MAX_KNEE_BEND = 135.0;

// keeps each message in step with the limit it reports
std::string number_text(double value)
{
  std::ostringstream text;
  text << value;
  return text.str();
}

class ConfigReader
{
public:
  explicit ConfigReader(std::vector<std::string> & errors)
  : errors(errors)
  {
  }

  bool read_section(
    const nlohmann::json & root, const std::string & file_name, const std::string & key,
    nlohmann::json & section)
  {
    if (!root.is_object()) {
      errors.push_back(file_name + ": root must be an object");
      return false;
    }

    if (!jitsuyo::assign_val(root, key, section)) {
      return false;
    }

    if (!section.is_object()) {
      errors.push_back(file_name + ": `" + key + "` must be an object");
      return false;
    }

    return true;
  }

  template<typename T>
  void read_value(
    const nlohmann::json & section, const std::string & section_name, const std::string & key,
    T & value)
  {
    try {
      jitsuyo::assign_val(section, key, value);
    } catch (const std::exception & error) {
      errors.push_back(section_name + "." + key + ": " + error.what());
    }
  }

  template<typename T>
  void read_map(
    const nlohmann::json & section, const std::string & section_name,
    std::map<std::string, T> & map)
  {
    for (const auto & item : section.items()) {
      T value = map.count(item.key()) ? map.at(item.key()) : T();
      read_value(section, section_name, item.key(), value);
      map[item.key()] = value;
    }
  }

private:
  std::vector<std::string> & errors;
};

void parse_kinematic(
  const nlohmann::json & kinematic, WalkConfig & config, std::vector<std::string> & errors)
{
  ConfigReader reader(errors);
  nlohmann::json section;

  if (reader.read_section(kinematic, "kinematic.json", "robot", section)) {
    reader.read_value(section, "robot", "urdf", config.robot.urdf_path);
    reader.read_value(section, "robot", "max_joint_velocity", config.robot.max_joint_velocity);
    reader.read_value(section, "robot", "stand_duration", config.robot.stand_duration);
    reader.read_value(
      section, "robot", "stand_directly_within", config.robot.stand_directly_within);
  }

  if (reader.read_section(kinematic, "kinematic.json", "timing", section)) {
    auto & timing = config.timing;
    reader.read_value(section, "timing", "single_support_duration", timing.single_support_duration);
    reader.read_value(
      section, "timing", "single_support_timesteps", timing.single_support_timesteps);
    reader.read_value(section, "timing", "double_support_ratio", timing.double_support_ratio);
    reader.read_value(
      section, "timing", "startend_double_support_ratio", timing.startend_double_support_ratio);
    reader.read_value(section, "timing", "replan_period", timing.replan_period);
    reader.read_value(section, "timing", "planned_steps", timing.planned_steps);
  }

  if (reader.read_section(kinematic, "kinematic.json", "posture", section)) {
    auto & posture = config.posture;
    reader.read_value(section, "posture", "walk_com_height", posture.walk_com_height);
    reader.read_value(section, "posture", "walk_foot_height", posture.walk_foot_height);
    reader.read_value(section, "posture", "walk_foot_rise_ratio", posture.walk_foot_rise_ratio);
    reader.read_value(section, "posture", "walk_trunk_pitch", posture.walk_trunk_pitch);
    reader.read_value(section, "posture", "initial_knee_bend", posture.initial_knee_bend);
  }

  if (reader.read_section(kinematic, "kinematic.json", "feet", section)) {
    auto & feet = config.feet;
    reader.read_value(section, "feet", "feet_spacing", feet.feet_spacing);
    reader.read_value(section, "feet", "foot_length", feet.foot_length);
    reader.read_value(section, "feet", "foot_width", feet.foot_width);
    reader.read_value(section, "feet", "zmp_margin", feet.zmp_margin);
    reader.read_value(section, "feet", "foot_zmp_target_x", feet.foot_zmp_target_x);
    reader.read_value(section, "feet", "foot_zmp_target_y", feet.foot_zmp_target_y);
  }

  if (reader.read_section(kinematic, "kinematic.json", "joints", section)) {
    nlohmann::json joint_section;
    if (reader.read_section(section, "kinematic.json `joints`", "offset", joint_section)) {
      reader.read_map(joint_section, "joints.offset", config.joints.offset);
    }
    if (reader.read_section(section, "kinematic.json `joints`", "direction", joint_section)) {
      reader.read_map(joint_section, "joints.direction", config.joints.direction);
    }
    if (reader.read_section(section, "kinematic.json `joints`", "arms", joint_section)) {
      reader.read_map(joint_section, "joints.arms", config.joints.arms);
    }
  }
}

void parse_walking(
  const nlohmann::json & walking, WalkConfig & config, std::vector<std::string> & errors)
{
  ConfigReader reader(errors);
  nlohmann::json section;

  if (reader.read_section(walking, "walking.json", "command", section)) {
    auto & command = config.command;
    reader.read_value(
      section, "command", "reference_step_duration", command.reference_step_duration);
    reader.read_value(section, "command", "max_forward_change", command.max_forward_change);
    reader.read_value(section, "command", "max_lateral_change", command.max_lateral_change);
    reader.read_value(section, "command", "max_turn_change", command.max_turn_change);
  }

  if (reader.read_section(walking, "walking.json", "limits", section)) {
    auto & limits = config.limits;
    reader.read_value(section, "limits", "max_forward", limits.max_forward);
    reader.read_value(section, "limits", "max_backward", limits.max_backward);
    reader.read_value(section, "limits", "max_lateral", limits.max_lateral);
    reader.read_value(section, "limits", "max_turn", limits.max_turn);
  }

  if (reader.read_section(walking, "walking.json", "odometry", section)) {
    auto & odometry = config.odometry;
    reader.read_value(section, "odometry", "forward", odometry.forward);
    reader.read_value(section, "odometry", "backward", odometry.backward);
    reader.read_value(section, "odometry", "left", odometry.left);
    reader.read_value(section, "odometry", "right", odometry.right);
  }
}

void require(bool is_satisfied, const std::string & message, std::vector<std::string> & errors)
{
  if (!is_satisfied) {
    errors.push_back(message);
  }
}

template<typename T>
void require_known_joints(
  const std::map<std::string, T> & joints, const std::string & section_name,
  std::vector<std::string> & errors)
{
  for (const auto & item : joints) {
    require(
      tachimawari::joint::JointId::by_name.count(item.first) > 0,
      section_name + ": unknown joint `" + item.first + "`", errors);
  }
}

}  // namespace

double TimingConfig::step_duration() const
{
  return single_support_duration * (1.0 + double_support_ratio);
}

bool ConfigResult::is_valid() const { return errors.empty(); }

ConfigResult parse_config(
  const nlohmann::json & walking, const nlohmann::json & kinematic, const WalkConfig & defaults)
{
  ConfigResult result{defaults, {}};

  parse_kinematic(kinematic, result.config, result.errors);
  parse_walking(walking, result.config, result.errors);

  auto validation_errors = validate_config(result.config);
  result.errors.insert(result.errors.end(), validation_errors.begin(), validation_errors.end());

  return result;
}

std::vector<std::string> validate_config(const WalkConfig & config)
{
  std::vector<std::string> errors;

  require(!config.robot.urdf_path.empty(), "robot.urdf must not be empty", errors);
  require(
    config.robot.max_joint_velocity > 0.0 &&
    config.robot.max_joint_velocity <= MAX_URDF_JOINT_VELOCITY,
    "robot.max_joint_velocity must be in (0, " + number_text(MAX_URDF_JOINT_VELOCITY) + "]",
    errors);
  require(config.robot.stand_duration > 0.0, "robot.stand_duration must be > 0", errors);
  require(
    config.robot.stand_directly_within.degree() >= 0.0,
    "robot.stand_directly_within must be >= 0", errors);

  const auto & timing = config.timing;
  require(
    timing.single_support_duration > 0.0, "timing.single_support_duration must be > 0", errors);
  require(
    timing.single_support_timesteps >= 4, "timing.single_support_timesteps must be >= 4",
    errors);
  require(timing.double_support_ratio >= 0.0, "timing.double_support_ratio must be >= 0", errors);
  require(
    timing.startend_double_support_ratio >= 0.0,
    "timing.startend_double_support_ratio must be >= 0", errors);
  require(
    timing.replan_period >= CONTROL_PERIOD, "timing.replan_period must be >= the control period",
    errors);
  // the last planned step only closes the plan, so one step never moves the robot
  require(timing.planned_steps >= 2, "timing.planned_steps must be >= 2", errors);

  const auto & posture = config.posture;
  require(
    posture.walk_com_height >= MIN_COM_HEIGHT && posture.walk_com_height <= MAX_COM_HEIGHT,
    "posture.walk_com_height must be in [" + number_text(MIN_COM_HEIGHT) + ", " +
    number_text(MAX_COM_HEIGHT) + "]", errors);
  require(posture.walk_foot_height > 0.0, "posture.walk_foot_height must be > 0", errors);
  require(
    posture.walk_foot_rise_ratio >= 0.0 && posture.walk_foot_rise_ratio < 0.5,
    "posture.walk_foot_rise_ratio must be in [0, 0.5)", errors);
  require(
    posture.initial_knee_bend.degree() > 0.0 &&
    posture.initial_knee_bend.degree() <= MAX_KNEE_BEND,
    "posture.initial_knee_bend must be in (0, " + number_text(MAX_KNEE_BEND) + "]", errors);

  const auto & feet = config.feet;
  require(feet.foot_length > 0.0, "feet.foot_length must be > 0", errors);
  require(feet.foot_width > 0.0, "feet.foot_width must be > 0", errors);
  require(
    feet.foot_width < feet.feet_spacing, "feet.foot_width must be < feet.feet_spacing", errors);
  require(feet.zmp_margin >= 0.0, "feet.zmp_margin must be >= 0", errors);

  require_known_joints(config.joints.offset, "joints.offset", errors);
  require_known_joints(config.joints.direction, "joints.direction", errors);
  require_known_joints(config.joints.arms, "joints.arms", errors);
  for (const auto & item : config.joints.direction) {
    require(
      item.second == 1.0 || item.second == -1.0,
      "joints.direction: `" + item.first + "` must be 1 or -1", errors);
  }

  const auto & command = config.command;
  require(
    command.reference_step_duration > 0.0, "command.reference_step_duration must be > 0", errors);
  require(command.max_forward_change > 0.0, "command.max_forward_change must be > 0", errors);
  require(command.max_lateral_change > 0.0, "command.max_lateral_change must be > 0", errors);
  require(command.max_turn_change.degree() > 0.0, "command.max_turn_change must be > 0", errors);

  const auto & limits = config.limits;
  require(limits.max_forward >= 0.0, "limits.max_forward must be >= 0", errors);
  require(limits.max_backward >= 0.0, "limits.max_backward must be >= 0", errors);
  require(limits.max_lateral >= 0.0, "limits.max_lateral must be >= 0", errors);
  require(limits.max_turn.degree() >= 0.0, "limits.max_turn must be >= 0", errors);

  const auto & odometry = config.odometry;
  require(
    odometry.forward > 0.0 && odometry.backward > 0.0 && odometry.left > 0.0 &&
    odometry.right > 0.0, "odometry coefficients must be > 0", errors);

  return errors;
}

ConfigResult load_config_folder(const std::string & path)
{
  ConfigResult result{WalkConfig(), {}};
  nlohmann::json walking;
  nlohmann::json kinematic;

  try {
    if (!jitsuyo::load_config(path, "walking.json", walking)) {
      result.errors.push_back("cannot open " + path + "walking.json");
    }
    if (!jitsuyo::load_config(path, "kinematic.json", kinematic)) {
      result.errors.push_back("cannot open " + path + "kinematic.json");
    }
  } catch (const std::exception & error) {
    result.errors.push_back(std::string("invalid JSON: ") + error.what());
  }

  if (!result.errors.empty()) {
    return result;
  }

  return parse_config(walking, kinematic, WalkConfig());
}

}  // namespace hokou
