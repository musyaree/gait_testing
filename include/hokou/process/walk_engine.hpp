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

#ifndef HOKOU__PROCESS__WALK_ENGINE_HPP_
#define HOKOU__PROCESS__WALK_ENGINE_HPP_

#include <memory>
#include <optional>
#include <string>

#include "hokou/config/walk_config.hpp"
#include "hokou/process/command_shaper.hpp"
#include "hokou/process/gait_port.hpp"
#include "hokou/process/joint_mapper.hpp"
#include "hokou/process/odometry.hpp"
#include "hokou/process/stand_ease.hpp"
#include "hokou/process/walk_state.hpp"
#include "hokou/process/walk_types.hpp"

namespace hokou
{

// same fields and units as walking/set_walking
struct WalkRequest
{
  bool is_running = false;
  double x_move = 0.0;
  double y_move = 0.0;
  double a_move = 0.0;
  bool aim_on = false;
};

// only what arrived since the last tick, the engine keeps the latest of each
struct EngineInput
{
  std::optional<WalkRequest> request;
  std::optional<bool> is_action_running;
  std::optional<ServoAngles> current_servos;
  // clockwise positive
  std::optional<keisan::Angle<double>> imu_yaw;
  // field position in centimeter
  std::optional<keisan::Point2> requested_odometry;
};

struct WalkStatus
{
  // stays true while the last steps of a stop are taken
  bool is_running = false;
  WalkAmplitude amplitude;
  keisan::Point2 odometry{0.0, 0.0};
};

struct EngineOutput
{
  // empty during an action and before the joints are first reported
  std::optional<ServoAngles> servos;
  WalkState state = WalkState::Settling;
  WalkStatus status;
  // centimeter, zero except on the tick a step lands
  // Point2() leaves x and y uninitialized
  keisan::Point2 delta_position{0.0, 0.0};
  bool is_command_clamped = false;
  // odometry then uses the planned turn
  bool is_imu_missing = false;
  // set once when the stand after an action is eased, the action may not end at the stand pose
  std::optional<JointGap> slow_stand_gap;
  // the gait threw, so the last servos are held and walking restarts next tick
  std::optional<std::string> failure;
  // the robot keeps the previous steps
  bool is_replan_failed = false;
};

// ids without a previous value pass through unchanged
ServoAngles limit_speed(
  const ServoAngles & previous, const ServoAngles & target, const keisan::Angle<double> & max_step);

// pure logic so it can be tested without ros or placo
class WalkEngine
{
public:
  WalkEngine(const WalkConfig & config, std::unique_ptr<GaitPort> gait);

  EngineOutput tick(const EngineInput & input);
  WalkState state() const;

private:
  void apply_action(GaitAction action);
  // returns the farthest joint when an action ended far from the stand
  std::optional<JointGap> start_from_current(const ServoAngles & stand);
  std::optional<ServoAngles> servos_toward(const ServoAngles & target);
  // called once per landed step
  void adjust_steps();
  // there is nothing left to slow down, so the plan ends with one step in place
  void close_when_in_place();
  bool is_imu_fresh() const;

  std::unique_ptr<GaitPort> gait;
  CommandShaper shaper;
  JointMapper mapper;
  Odometry odometry;
  keisan::Angle<double> max_servo_step;
  double stand_duration;
  keisan::Angle<double> stand_directly_within;

  WalkState current_state = WalkState::Settling;
  WalkRequest request;
  bool is_action_running = false;
  std::optional<ServoAngles> current_servos;
  int ticks_since_imu;

  StepCommand target_command;
  StepCommand applied_command;
  // empty means the next output starts from the current servo angles
  ServoAngles last_output;
  // only while settling, once the joints are reported
  std::optional<StandEase> stand_ease;
  bool is_after_action = false;

  int tick_number = 0;
  // only for the tick after the failure
  bool has_failed = false;
  // failures closer than the window to the previous one add up
  int failure_count = 0;
  int last_failure_tick = 0;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__WALK_ENGINE_HPP_
