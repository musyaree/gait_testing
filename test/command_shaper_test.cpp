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

#include <cmath>
#include <limits>

#include "hokou/process/command_shaper.hpp"

using hokou::CommandConfig;
using hokou::CommandShaper;
using hokou::LimitsConfig;
using hokou::StepCommand;

namespace
{

const double REFERENCE_DURATION = CommandConfig().reference_step_duration;

CommandShaper make_shaper(double step_duration)
{
  return CommandShaper(CommandConfig(), LimitsConfig(), step_duration);
}

}  // namespace

TEST(CommandShaper, KeepsSpeedWhenStepsAreLonger)
{
  // twice the duration needs twice the step for the same speed
  const auto shaped =
    make_shaper(2.0 * REFERENCE_DURATION).amplitude_to_step(10.0, 0.0, 0.0, false);
  EXPECT_NEAR(shaped.step.forward, 0.04, 1e-12);
  EXPECT_FALSE(shaped.is_clamped);
}

TEST(CommandShaper, StepIsTwiceTheAmplitudeAtReferenceDuration)
{
  const auto shaped = make_shaper(REFERENCE_DURATION).amplitude_to_step(10.0, 5.0, 4.0, false);
  EXPECT_NEAR(shaped.step.forward, 0.02, 1e-12);
  EXPECT_NEAR(shaped.step.lateral, 0.01, 1e-12);
  EXPECT_NEAR(shaped.step.turn.degree(), 4.0, 1e-12);
}

TEST(CommandShaper, AimFlipsTheTurnDirection)
{
  const auto shaped = make_shaper(REFERENCE_DURATION).amplitude_to_step(0.0, 0.0, 4.0, true);
  EXPECT_NEAR(shaped.step.turn.degree(), -4.0, 1e-12);
}

TEST(CommandShaper, ClampsEachAxisToItsLimit)
{
  const auto shaper = make_shaper(REFERENCE_DURATION);
  const LimitsConfig limits;

  const auto forward = shaper.amplitude_to_step(100.0, 100.0, 100.0, false);
  EXPECT_DOUBLE_EQ(forward.step.forward, limits.max_forward);
  EXPECT_DOUBLE_EQ(forward.step.lateral, limits.max_lateral);
  EXPECT_DOUBLE_EQ(forward.step.turn.degree(), limits.max_turn.degree());
  EXPECT_TRUE(forward.is_clamped);

  const auto backward = shaper.amplitude_to_step(-100.0, -100.0, -100.0, false);
  EXPECT_DOUBLE_EQ(backward.step.forward, -limits.max_backward);
  EXPECT_DOUBLE_EQ(backward.step.lateral, -limits.max_lateral);
  EXPECT_DOUBLE_EQ(backward.step.turn.degree(), -limits.max_turn.degree());
  EXPECT_TRUE(backward.is_clamped);
}

TEST(CommandShaper, NonFiniteInputBecomesZero)
{
  const auto shaper = make_shaper(REFERENCE_DURATION);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();

  EXPECT_TRUE(shaper.amplitude_to_step(nan, 0.0, 0.0, false).step.is_zero());
  EXPECT_TRUE(shaper.amplitude_to_step(0.0, infinity, 0.0, false).step.is_zero());
  EXPECT_TRUE(shaper.amplitude_to_step(10.0, 0.0, nan, false).step.is_zero());
  EXPECT_FALSE(shaper.amplitude_to_step(nan, 0.0, 0.0, false).is_clamped);
}

TEST(CommandShaper, CommandTowardMovesByAtMostTheMaximum)
{
  const auto shaper = make_shaper(REFERENCE_DURATION);
  const CommandConfig command;

  StepCommand target;
  target.forward = 0.06;
  target.lateral = -0.03;
  target.turn = keisan::make_degree(-30.0);

  const auto next = shaper.command_toward(StepCommand(), target);
  EXPECT_NEAR(next.forward, command.max_forward_change, 1e-12);
  EXPECT_NEAR(next.lateral, -command.max_lateral_change, 1e-12);
  EXPECT_NEAR(next.turn.degree(), -command.max_turn_change.degree(), 1e-12);
}

TEST(CommandShaper, CommandTowardReachesNearTargets)
{
  const auto shaper = make_shaper(REFERENCE_DURATION);
  StepCommand previous;
  previous.forward = 0.03;
  StepCommand target;
  target.forward = 0.035;
  target.turn = keisan::make_degree(2.0);

  const auto next = shaper.command_toward(previous, target);
  EXPECT_DOUBLE_EQ(next.forward, 0.035);
  EXPECT_DOUBLE_EQ(next.turn.degree(), 2.0);
}

TEST(StepCommand, IsZeroOnlyWhenEveryAxisIsZero)
{
  StepCommand step;
  EXPECT_TRUE(step.is_zero());
  step.turn = keisan::make_degree(1.0);
  EXPECT_FALSE(step.is_zero());
}
