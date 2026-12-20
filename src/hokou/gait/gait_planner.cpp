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


#include "hokou/gait/gait_planner.hpp"

#include <algorithm>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "hokou/gait/urdf.hpp"
#include "hokou/process/walk_types.hpp"
#include "placo/humanoid/footsteps_planner_repetitive.h"
#include "placo/humanoid/humanoid_parameters.h"
#include "placo/humanoid/humanoid_robot.h"
#include "placo/humanoid/walk_pattern_generator.h"
#include "placo/humanoid/walk_tasks.h"
#include "placo/kinematics/kinematics_solver.h"
#include "placo/model/spatial.h"
#include "placo/tools/utils.h"

namespace hokou
{

namespace
{

// below this the leg counts as straight, the ik solution to avoid
constexpr double MIN_STAND_KNEE = 5.0;
constexpr double MAX_FOOT_ERROR = 0.005;

// the planner needs one more step to close the plan
constexpr int STOP_STEPS = 1;

using placo::humanoid::FootstepsPlanner;
using placo::humanoid::HumanoidRobot;
using placo::humanoid::WalkPatternGenerator;

placo::humanoid::HumanoidParameters make_parameters(const WalkConfig & config)
{
  placo::humanoid::HumanoidParameters parameters;
  parameters.single_support_duration = config.timing.single_support_duration;
  parameters.single_support_timesteps = config.timing.single_support_timesteps;
  parameters.double_support_ratio = config.timing.double_support_ratio;
  parameters.startend_double_support_ratio = config.timing.startend_double_support_ratio;
  parameters.zmp_margin = config.feet.zmp_margin;
  parameters.walk_foot_height = config.posture.walk_foot_height;
  parameters.walk_foot_rise_ratio = config.posture.walk_foot_rise_ratio;
  parameters.walk_com_height = config.posture.walk_com_height;
  parameters.walk_trunk_pitch = config.posture.walk_trunk_pitch.radian();
  parameters.walk_max_dx_forward = config.limits.max_forward;
  parameters.walk_max_dx_backward = config.limits.max_backward;
  parameters.walk_max_dy = config.limits.max_lateral;
  parameters.walk_max_dtheta = config.limits.max_turn.radian();
  parameters.feet_spacing = config.feet.feet_spacing;
  parameters.foot_width = config.feet.foot_width;
  parameters.foot_length = config.feet.foot_length;
  parameters.foot_zmp_target_x = config.feet.foot_zmp_target_x;
  parameters.foot_zmp_target_y = config.feet.foot_zmp_target_y;
  return parameters;
}

Eigen::Affine3d middle_frame(const Eigen::Affine3d & left, const Eigen::Affine3d & right)
{
  return placo::tools::flatten_on_floor(placo::tools::interpolate_frames(left, right, 0.5));
}

// the joints on the way to a foot move with the walk tasks
std::set<std::string> leg_joints(const HumanoidRobot & robot)
{
  std::set<std::string> joints;
  for (const auto foot : {robot.left_foot, robot.right_foot}) {
    for (const int joint : robot.model.supports[robot.model.frames[foot].parent_joint]) {
      joints.insert(robot.model.names[joint]);
    }
  }
  return joints;
}

}  // namespace

struct GaitPlanner::Internals
{
  WalkConfig config;
  std::unique_ptr<placo::humanoid::HumanoidRobot> robot;
  std::unique_ptr<placo::kinematics::KinematicsSolver> solver;
  placo::humanoid::WalkTasks tasks;

  Eigen::Affine3d left_target;
  Eigen::Affine3d right_target;
  Eigen::Vector3d com_target;
  Eigen::Matrix3d trunk_target;

  // the pattern generator keeps a reference to these
  placo::humanoid::HumanoidParameters parameters;
  std::unique_ptr<placo::humanoid::FootstepsPlannerRepetitive> footstep_planner;
  std::unique_ptr<WalkPatternGenerator> pattern_generator;
  WalkPatternGenerator::Trajectory trajectory;

  bool is_walking = false;
  bool is_stop_requested = false;
  StepCommand command;
  double time = 0.0;
  double last_replan = 0.0;

  double current_support_start = 0.0;
  bool was_single_support = false;
  Eigen::Affine3d last_step_frame;

  void configure_footsteps()
  {
    if (is_stop_requested) {
      footstep_planner->configure(0.0, 0.0, 0.0, STOP_STEPS);
    } else {
      footstep_planner->configure(
        command.forward, command.lateral, command.turn.radian(), config.timing.planned_steps);
    }
  }

  // true when the replan failed and the previous steps were kept
  bool replan_when_possible()
  {
    if (time - last_replan <= config.timing.replan_period ||
      !pattern_generator->can_replan_supports(trajectory, time))
    {
      return false;
    }

    configure_footsteps();
    auto supports =
      pattern_generator->replan_supports(*footstep_planner, trajectory, time, last_replan);
    trajectory = pattern_generator->replan(supports, trajectory, time);
    last_replan = time;
    return !trajectory.replan_success;
  }

  // a step has landed when the support after one foot begins
  std::optional<StepTaken> detect_landing()
  {
    auto support = trajectory.get_support(time);
    if (support.t_start == current_support_start) {
      return std::nullopt;
    }
    current_support_start = support.t_start;

    const bool has_landed = was_single_support;
    was_single_support = !support.is_both();
    if (!has_landed) {
      return std::nullopt;
    }

    const Eigen::Affine3d frame =
      middle_frame(trajectory.get_T_world_left(time), trajectory.get_T_world_right(time));
    const Eigen::Affine3d delta = last_step_frame.inverse() * frame;
    last_step_frame = frame;

    StepTaken step;
    step.forward = delta.translation().x();
    step.lateral = delta.translation().y();
    step.turn = keisan::make_radian(placo::model::matrix_to_rpy(delta.rotation()).z());
    return step;
  }

  // standing continues where walking stopped
  void finish_walking()
  {
    const double end = trajectory.t_end;
    left_target = trajectory.get_T_world_left(end);
    right_target = trajectory.get_T_world_right(end);
    com_target = trajectory.get_p_world_CoM(end);
    trunk_target = trajectory.get_R_world_trunk(end);
    is_walking = false;
    is_stop_requested = false;
  }

  void solve_stand()
  {
    tasks.update_tasks(left_target, right_target, com_target, trunk_target);
    robot->update_kinematics();
    solver->solve(true);
    robot->update_kinematics();
  }

  void check_stand() const
  {
    const double foot_error = std::max(
      (robot->get_T_world_left().translation() - left_target.translation()).norm(),
      (robot->get_T_world_right().translation() - right_target.translation()).norm());
    if (foot_error > MAX_FOOT_ERROR) {
      throw std::runtime_error(
        "stand pose misses the feet targets by " + std::to_string(foot_error) + " m");
    }

    const double left_knee = keisan::make_radian(robot->get_joint("left_knee")).degree();
    const double right_knee = keisan::make_radian(robot->get_joint("right_knee")).degree();
    if (left_knee > -MIN_STAND_KNEE || right_knee < MIN_STAND_KNEE) {
      throw std::runtime_error(
        "stand pose has straight or reversed knees (left " + std::to_string(left_knee) +
        ", right " + std::to_string(right_knee) + " degree)");
    }
  }
};

GaitPlanner::GaitPlanner(const WalkConfig & config, const std::string & robot_model_directory)
: internals(std::make_unique<Internals>())
{
  internals->config = config;

  const std::string urdf_path = resolve_urdf_path(config.robot.urdf_path, robot_model_directory);
  const std::string urdf_text = remove_geometry(read_text_file(urdf_path));

  internals->robot = std::make_unique<placo::humanoid::HumanoidRobot>(
    urdf_path, placo::model::RobotWrapper::IGNORE_COLLISIONS, urdf_text);
  auto & robot = *internals->robot;

  // start bent, the solver never leaves the straight knee solution by itself
  const double knee = config.posture.initial_knee_bend.radian();
  robot.set_joint("left_knee", -knee);
  robot.set_joint("right_knee", knee);
  robot.update_kinematics();

  internals->solver = std::make_unique<placo::kinematics::KinematicsSolver>(robot);
  auto & solver = *internals->solver;
  solver.dt = CONTROL_PERIOD;
  solver.enable_joint_limits(true);

  internals->tasks.initialize_tasks(&solver, &robot);

  // free joints drift and move the com, so the legs would differ per start
  auto & upper_body_task = solver.add_joints_task();
  const std::set<std::string> legs = leg_joints(robot);
  for (const auto & name : robot.joint_names()) {
    if (legs.count(name) > 0) {
      continue;
    }
    const auto arm = config.joints.arms.find(name);
    const double target = arm == config.joints.arms.end() ? 0.0 : arm->second.radian();
    robot.set_joint(name, target);
    upper_body_task.set_joint(name, target);
  }
  upper_body_task.configure("upper_body", "soft", 1.0);

  // leg angles come from ik, only spacing, com height and trunk pitch are given
  internals->tasks.reach_initial_pose(
    Eigen::Affine3d::Identity(), config.feet.feet_spacing, config.posture.walk_com_height,
    config.posture.walk_trunk_pitch.radian());

  internals->left_target = Eigen::Affine3d::Identity();
  internals->right_target = Eigen::Affine3d::Identity();
  internals->right_target.translation().y() = -config.feet.feet_spacing;
  // kept so standing holds exactly the initial pose
  internals->com_target =
    Eigen::Vector3d(0.0, -config.feet.feet_spacing / 2.0, config.posture.walk_com_height);
  internals->trunk_target =
    placo::model::rpy_to_matrix(0.0, config.posture.walk_trunk_pitch.radian(), 0.0);

  internals->check_stand();

  // set after the initial pose so they do not slow it down
  robot.set_velocity_limits(config.robot.max_joint_velocity);
  solver.enable_velocity_limits(true);

  internals->parameters = make_parameters(config);
  internals->footstep_planner =
    std::make_unique<placo::humanoid::FootstepsPlannerRepetitive>(internals->parameters);
  internals->pattern_generator =
    std::make_unique<WalkPatternGenerator>(robot, internals->parameters);
}

GaitPlanner::~GaitPlanner() = default;

void GaitPlanner::start_walking(const StepCommand & command)
{
  if (internals->is_walking) {
    throw std::logic_error("start_walking called while walking");
  }

  auto & robot = *internals->robot;
  internals->command = command;
  internals->is_stop_requested = false;

  const Eigen::Affine3d left = placo::tools::flatten_on_floor(robot.get_T_world_left());
  const Eigen::Affine3d right = placo::tools::flatten_on_floor(robot.get_T_world_right());

  internals->configure_footsteps();
  auto footsteps = internals->footstep_planner->plan(HumanoidRobot::Left, left, right);
  auto supports = FootstepsPlanner::make_supports(
    footsteps, internals->time, true, internals->parameters.has_double_support(), true);
  internals->trajectory =
    internals->pattern_generator->plan(supports, robot.com_world(), internals->time);

  internals->last_replan = internals->time;
  internals->current_support_start = internals->trajectory.get_support(internals->time).t_start;
  internals->was_single_support = false;
  internals->last_step_frame = middle_frame(left, right);
  internals->is_walking = true;
}

void GaitPlanner::request_steps(const StepCommand & command)
{
  internals->command = command;
  internals->is_stop_requested = false;
}

void GaitPlanner::request_stop() { internals->is_stop_requested = true; }

void GaitPlanner::cancel_walking()
{
  if (!internals->is_walking) {
    return;
  }

  auto & robot = *internals->robot;
  const auto & config = internals->config;
  internals->left_target = placo::tools::flatten_on_floor(robot.get_T_world_left());
  internals->right_target = placo::tools::flatten_on_floor(robot.get_T_world_right());

  const Eigen::Affine3d middle = middle_frame(internals->left_target, internals->right_target);
  internals->com_target =
    middle.translation() + Eigen::Vector3d(0.0, 0.0, config.posture.walk_com_height);
  internals->trunk_target = middle.rotation() *
    placo::model::rpy_to_matrix(0.0, config.posture.walk_trunk_pitch.radian(), 0.0);

  internals->is_walking = false;
  internals->is_stop_requested = false;
}

GaitTick GaitPlanner::next_tick()
{
  GaitTick tick;
  if (!internals->is_walking) {
    internals->solve_stand();
    tick.joints = joint_angles();
    return tick;
  }

  auto & robot = *internals->robot;
  auto & trajectory = internals->trajectory;
  const double time = internals->time;

  // one ik step along the trajectory
  internals->tasks.update_tasks(trajectory, time);
  robot.update_kinematics();
  internals->solver->solve(true);

  // keeps the floating base from drifting
  if (!trajectory.support_is_both(time)) {
    robot.update_support_side(trajectory.support_side(time));
    robot.ensure_on_floor();
  }

  // then move the plan forward one tick
  tick.landed_step = internals->detect_landing();
  tick.is_replan_failed = internals->replan_when_possible();
  internals->time += CONTROL_PERIOD;

  if (internals->time >= internals->trajectory.t_end) {
    internals->finish_walking();
  }

  tick.joints = joint_angles();
  return tick;
}

bool GaitPlanner::is_walking() const { return internals->is_walking; }

ModelAngles GaitPlanner::joint_angles() const
{
  ModelAngles joints;
  for (const auto & name : internals->robot->joint_names()) {
    joints[name] = keisan::make_radian(internals->robot->get_joint(name));
  }
  return joints;
}

StandMeasure GaitPlanner::measure_stand() const
{
  auto & robot = *internals->robot;
  const Eigen::Vector3d left = robot.get_T_world_left().translation();
  const Eigen::Vector3d right = robot.get_T_world_right().translation();
  const Eigen::Affine3d middle = middle_frame(robot.get_T_world_left(), robot.get_T_world_right());
  const Eigen::Vector3d com = middle.inverse() * robot.com_world();

  StandMeasure measure;
  measure.com_forward = com.x();
  measure.com_lateral = com.y();
  measure.com_height = com.z();
  measure.trunk_pitch =
    keisan::make_radian(placo::model::matrix_to_rpy(robot.get_T_world_trunk().rotation()).y());
  measure.max_foot_error = std::max(
    (left - internals->left_target.translation()).norm(),
    (right - internals->right_target.translation()).norm());

  return measure;
}

}  // namespace hokou
