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

#include "hokou/process/walk_engine.hpp"

#include "keisan/angle/angle.hpp"
#include "keisan/number.hpp"

#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace hokou
{

namespace
{

constexpr double COMMAND_TOLERANCE = 1e-9;
// the imu sends every tick, so an older yaw means it stopped
constexpr int IMU_TIMEOUT_TICKS = 63;
constexpr int MAX_FAILURES = 3;
// one second, the gait is deterministic so failures this close will not recover
constexpr int FAILURE_WINDOW_TICKS = 125;

bool is_same_command(const StepCommand & first, const StepCommand & second)
{
  return std::fabs(first.forward - second.forward) < COMMAND_TOLERANCE &&
         std::fabs(first.lateral - second.lateral) < COMMAND_TOLERANCE &&
         std::fabs(first.turn.degree() - second.turn.degree()) < COMMAND_TOLERANCE;
}

}  // namespace

ServoAngles limit_speed(
  const ServoAngles & previous, const ServoAngles & target, const keisan::Angle<double> & max_step)
{
  ServoAngles result;
  for (const auto & servo : target) {
    const auto last = previous.find(servo.first);
    if (last == previous.end()) {
      result[servo.first] = servo.second;
      continue;
    }

    const auto step = keisan::clamp(servo.second - last->second, -max_step, max_step);
    result[servo.first] = last->second + step;
  }

  return result;
}

WalkEngine::WalkEngine(const WalkConfig & config, std::unique_ptr<GaitPort> gait)
: gait(std::move(gait)),
  shaper(config.command, config.limits, config.timing.step_duration()),
  mapper(config.joints),
  odometry(config.odometry),
  max_servo_step(keisan::make_radian(config.robot.max_joint_velocity * CONTROL_PERIOD)),
  stand_duration(config.robot.stand_duration),
  stand_directly_within(config.robot.stand_directly_within),
  // missing until the first yaw arrives
  ticks_since_imu(IMU_TIMEOUT_TICKS + 1)
{
}

EngineOutput WalkEngine::tick(const EngineInput & input)
{
  tick_number += 1;

  // keep the latest of each message
  if (input.request.has_value()) {
    request = *input.request;
  }
  if (input.is_action_running.has_value()) {
    is_action_running = *input.is_action_running;
  }
  if (input.current_servos.has_value()) {
    current_servos = *input.current_servos;
  }
  ticks_since_imu += 1;
  if (input.imu_yaw.has_value()) {
    odometry.set_heading(*input.imu_yaw);
    ticks_since_imu = 0;
  }
  if (input.requested_odometry.has_value()) {
    odometry.set_position(*input.requested_odometry);
  }

  // command to step size
  const ShapedCommand shaped =
    shaper.amplitude_to_step(request.x_move, request.y_move, request.a_move, request.aim_on);
  target_command = shaped.step;

  // state first, so a new walk starts this tick
  WalkEvents events;
  events.is_action_running = is_action_running;
  events.is_run_requested = request.is_running;
  events.is_stand_reached = stand_ease.has_value() && stand_ease->is_reached(last_output);
  events.is_trajectory_finished = !gait->is_walking();
  events.has_failed = has_failed;
  has_failed = false;

  const Transition transition = next_transition(current_state, events);
  current_state = transition.next;
  // the ease only belongs to settling
  if (current_state != WalkState::Settling) {
    stand_ease.reset();
  }

  EngineOutput output;
  try {
    apply_action(transition.action);

    // no servos output during action movement
    if (current_state != WalkState::Suspended) {
      const GaitTick gait_tick = gait->next_tick();
      const ServoAngles target = mapper.to_servo(gait_tick.joints);
      output.is_replan_failed = gait_tick.is_replan_failed;
      // steps change only on landing
      if (gait_tick.landed_step.has_value()) {
        output.delta_position = odometry.add_step(*gait_tick.landed_step, is_imu_fresh());
        adjust_steps();
      }
      if (last_output.empty() && current_servos.has_value()) {
        output.slow_stand_gap = start_from_current(target);
      }
      output.servos = servos_toward(target);
    }
  } catch (const std::exception & error) {
    if (tick_number - last_failure_tick > FAILURE_WINDOW_TICKS) {
      failure_count = 0;
    }
    failure_count += 1;
    last_failure_tick = tick_number;
    if (failure_count >= MAX_FAILURES) {
      throw std::runtime_error(std::string("the gait keeps failing, last: ") + error.what());
    }

    has_failed = true;
    output.failure = error.what();
    // the gait gave no pose, so the servos stay where they were
    if (current_state != WalkState::Suspended && !last_output.empty()) {
      output.servos = last_output;
    }
  }

  output.state = current_state;
  output.is_command_clamped = request.is_running && shaped.is_clamped;
  output.is_imu_missing = !is_imu_fresh();
  output.status.is_running = is_stepping(current_state);
  output.status.amplitude = shaper.step_to_amplitude(applied_command);
  output.status.odometry = odometry.position();
  return output;
}

std::optional<JointGap> WalkEngine::start_from_current(const ServoAngles & stand)
{
  // joints that do not report start at the stand
  for (const auto & [id, angle] : stand) {
    const auto current = current_servos->find(id);
    last_output[id] = current == current_servos->end() ? angle : current->second;
  }
  stand_ease.emplace(last_output, stand, stand_duration, stand_directly_within);

  std::optional<JointGap> gap;
  if (is_after_action && !stand_ease->is_direct()) {
    gap = stand_ease->largest_gap();
  }
  is_after_action = false;
  return gap;
}

std::optional<ServoAngles> WalkEngine::servos_toward(const ServoAngles & target)
{
  if (last_output.empty()) {
    return std::nullopt;
  }

  // the joint speed limit still wins when stand_duration is too short
  ServoAngles goal = target;
  if (stand_ease.has_value()) {
    goal = stand_ease->next_goal(target);
  }

  last_output = limit_speed(last_output, goal, max_servo_step);
  return last_output;
}

void WalkEngine::adjust_steps()
{
  // stopping slows down one change per step, the same way walking changes speed
  const StepCommand goal = current_state == WalkState::Walking ? target_command : StepCommand();
  if (is_same_command(goal, applied_command)) {
    return;
  }

  applied_command = shaper.command_toward(applied_command, goal);
  gait->request_steps(applied_command);
  close_when_in_place();
}

void WalkEngine::close_when_in_place()
{
  if (current_state == WalkState::Stopping && applied_command.is_zero()) {
    gait->request_stop();
  }
}

bool WalkEngine::is_imu_fresh() const { return ticks_since_imu <= IMU_TIMEOUT_TICKS; }

WalkState WalkEngine::state() const { return current_state; }

void WalkEngine::apply_action(GaitAction action)
{
  switch (action) {
    case GaitAction::None:
      break;

    case GaitAction::Start:
      applied_command = shaper.command_toward(StepCommand(), target_command);
      gait->start_walking(applied_command);
      break;

    // speeds up again from the step that was slowing down
    case GaitAction::Resume:
      applied_command = shaper.command_toward(applied_command, target_command);
      gait->request_steps(applied_command);
      break;

    // otherwise the steps slow down first
    case GaitAction::Stop:
      close_when_in_place();
      break;

    // an action moved the servos, so start again from the current servo angles
    case GaitAction::Suspend:
      is_after_action = true;
      [[fallthrough]];

    case GaitAction::Restart:
      gait->cancel_walking();
      applied_command = StepCommand();
      last_output.clear();
      break;
  }
}

}  // namespace hokou
