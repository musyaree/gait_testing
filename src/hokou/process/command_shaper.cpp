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

#include "hokou/process/command_shaper.hpp"

#include <cmath>

#include "hokou/process/walk_types.hpp"
#include "keisan/keisan.hpp"

namespace hokou
{

namespace
{

// one step covers twice the commanded amplitude
constexpr double STEP_PER_AMPLITUDE = 2.0;
constexpr double MILLIMETER_TO_METER = 0.001;

double clamp_value(double value, double min, double max, bool & is_clamped)
{
  const double clamped = keisan::clamp(value, min, max);
  is_clamped |= clamped != value;
  return clamped;
}

double move_toward(double previous, double target, double max_change)
{
  return previous + keisan::clamp(target - previous, -max_change, max_change);
}

}  // namespace

CommandShaper::CommandShaper(
  const CommandConfig & command, const LimitsConfig & limits, double step_duration)
: command(command), limits(limits), step_duration(step_duration)
{
}

ShapedCommand CommandShaper::amplitude_to_step(
  double x_move, double y_move, double a_move, bool aim_on) const
{
  ShapedCommand result;
  if (!std::isfinite(x_move) || !std::isfinite(y_move) || !std::isfinite(a_move)) {
    return result;
  }

  // keeps the commanded speed when the step duration changes
  const double scale = step_duration / command.reference_step_duration;
  const double forward = STEP_PER_AMPLITUDE * x_move * MILLIMETER_TO_METER * scale;
  const double lateral = STEP_PER_AMPLITUDE * y_move * MILLIMETER_TO_METER * scale;
  // aiming turns the other way
  const double turn = (aim_on ? -a_move : a_move) * scale;

  const double max_turn = limits.max_turn.degree();
  result.step.forward =
    clamp_value(forward, -limits.max_backward, limits.max_forward, result.is_clamped);
  result.step.lateral =
    clamp_value(lateral, -limits.max_lateral, limits.max_lateral, result.is_clamped);
  result.step.turn = keisan::make_degree(clamp_value(turn, -max_turn, max_turn, result.is_clamped));

  return result;
}

WalkAmplitude CommandShaper::step_to_amplitude(const StepCommand & step) const
{
  const double scale = step_duration / command.reference_step_duration;
  const double meter_per_amplitude = STEP_PER_AMPLITUDE * MILLIMETER_TO_METER * scale;

  WalkAmplitude amplitude;
  amplitude.x = step.forward / meter_per_amplitude;
  amplitude.y = step.lateral / meter_per_amplitude;
  amplitude.a = keisan::make_degree(step.turn.degree() / scale).radian() / 2.0;
  return amplitude;
}

StepCommand CommandShaper::command_toward(
  const StepCommand & previous, const StepCommand & target) const
{
  StepCommand result;
  result.forward = move_toward(previous.forward, target.forward, command.max_forward_change);
  result.lateral = move_toward(previous.lateral, target.lateral, command.max_lateral_change);
  result.turn = keisan::make_degree(
    move_toward(
      previous.turn.degree(), target.turn.degree(), command.max_turn_change.degree()));

  return result;
}

}  // namespace hokou
