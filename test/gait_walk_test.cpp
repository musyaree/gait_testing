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

using hokou::CONTROL_PERIOD;
using hokou::GaitPlanner;
using hokou::GaitTick;
using hokou::ModelAngles;
using hokou::StepCommand;
using hokou::WalkConfig;

namespace
{

constexpr double MAX_WALK_SECONDS = 20.0;

StepCommand command(double forward, double lateral, double turn)
{
  StepCommand step;
  step.forward = forward;
  step.lateral = lateral;
  step.turn = keisan::make_degree(turn);
  return step;
}

struct Walked
{
  int steps = 0;
  double forward = 0.0;
  double lateral = 0.0;
  keisan::Angle<double> turn = keisan::make_degree(0.0);
  keisan::Angle<double> max_joint_change = keisan::make_degree(0.0);
  double duration = 0.0;
};

void walk_tick(GaitPlanner & planner, Walked & walked)
{
  const ModelAngles previous = planner.joint_angles();
  const GaitTick tick = planner.next_tick();
  for (const auto & joint : tick.joints) {
    const auto change = keisan::make_degree(
      std::fabs((joint.second - previous.at(joint.first)).degree()));
    walked.max_joint_change = std::max(walked.max_joint_change, change);
  }
  walked.duration += CONTROL_PERIOD;

  if (tick.landed_step.has_value()) {
    walked.steps += 1;
    walked.forward += tick.landed_step->forward;
    walked.lateral += tick.landed_step->lateral;
    walked.turn += tick.landed_step->turn;
  }
}

void walk_for(GaitPlanner & planner, double seconds, Walked & walked)
{
  for (double time = 0.0; time < seconds; time += CONTROL_PERIOD) {
    walk_tick(planner, walked);
  }
}

// gives up after a while so a plan that never closes fails the test instead of hanging
void walk_until_stopped(GaitPlanner & planner, Walked & walked)
{
  for (double time = 0.0; time < MAX_WALK_SECONDS && planner.is_walking();
    time += CONTROL_PERIOD)
  {
    walk_tick(planner, walked);
  }
}

keisan::Angle<double> max_difference(const ModelAngles & first, const ModelAngles & second)
{
  auto largest = keisan::make_degree(0.0);
  for (const auto & joint : first) {
    const auto difference = keisan::make_degree(
      std::fabs((joint.second - second.at(joint.first)).degree()));
    largest = std::max(largest, difference);
  }
  return largest;
}

Walked walk_and_stop(GaitPlanner & planner, const StepCommand & step, double seconds)
{
  Walked walked;
  planner.start_walking(step);
  walk_for(planner, seconds, walked);
  planner.request_stop();
  walk_until_stopped(planner, walked);
  return walked;
}

}  // namespace

TEST(GaitPlannerWalk, WalksForwardThenStandsStill)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const Walked walked = walk_and_stop(planner, command(0.04, 0.0, 0.0), 6.0);
  std::cout << "forward " << walked.forward << " m in " << walked.duration << " s over "
            << walked.steps << " steps, " << walked.forward / walked.duration << " m/s\n";

  ASSERT_FALSE(planner.is_walking());
  // about one step per single support duration
  EXPECT_NEAR(walked.steps, walked.duration / WalkConfig().timing.step_duration(), 4.0);
  EXPECT_GT(walked.forward, 0.3);
  EXPECT_NEAR(walked.lateral, 0.0, 0.01);
  EXPECT_NEAR(walked.turn.degree(), 0.0, 1.0);

  // after the stop the pose holds still with the com over the feet
  const ModelAngles first = planner.next_tick().joints;
  const ModelAngles second = planner.next_tick().joints;
  for (const auto & joint : first) {
    EXPECT_NEAR(joint.second.radian(), second.at(joint.first).radian(), 1e-4) << joint.first;
  }
  const auto stand = planner.measure_stand();
  EXPECT_NEAR(stand.com_height, WalkConfig().posture.walk_com_height, 0.005);
  EXPECT_NEAR(stand.com_lateral, 0.0, 0.01);
}

TEST(GaitPlannerWalk, JointsStayWithinTheVelocityLimit)
{
  const WalkConfig config = siber_config();
  GaitPlanner planner(config, ROBOT_MODEL_DIRECTORY);
  const Walked walked = walk_and_stop(planner, command(0.06, 0.0, 0.0), 4.0);
  const double limit = config.robot.max_joint_velocity * CONTROL_PERIOD;
  std::cout << "largest joint change " << walked.max_joint_change.radian() << " rad, limit "
            << limit << "\n";
  EXPECT_LE(walked.max_joint_change.radian(), limit * 1.01);
}

TEST(GaitPlannerWalk, PositiveTurnTurnsLeft)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const Walked walked = walk_and_stop(planner, command(0.0, 0.0, 10.0), 4.0);
  std::cout << "turned " << walked.turn.degree() << " degree over " << walked.steps << " steps\n";
  EXPECT_GT(walked.turn.degree(), 20.0);
}

TEST(GaitPlannerWalk, PositiveLateralStepsLeft)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const Walked walked = walk_and_stop(planner, command(0.0, 0.02, 0.0), 4.0);
  std::cout << "lateral " << walked.lateral << " m over " << walked.steps << " steps\n";
  EXPECT_GT(walked.lateral, 0.05);
  EXPECT_NEAR(walked.forward, 0.0, 0.01);
}

TEST(GaitPlannerWalk, NewCommandsTakeEffectWhileWalking)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  Walked forward;
  planner.start_walking(command(0.04, 0.0, 0.0));
  walk_for(planner, 3.0, forward);

  Walked backward;
  planner.request_steps(command(-0.02, 0.0, 0.0));
  walk_for(planner, 4.0, backward);
  planner.request_stop();
  walk_until_stopped(planner, backward);

  EXPECT_GT(forward.forward, 0.1);
  EXPECT_LT(backward.forward, -0.02);
}

TEST(GaitPlannerWalk, WalksAgainAfterStopping)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const Walked first = walk_and_stop(planner, command(0.04, 0.0, 0.0), 2.0);
  const Walked second = walk_and_stop(planner, command(0.04, 0.0, 0.0), 2.0);
  EXPECT_GT(first.forward, 0.1);
  EXPECT_GT(second.forward, 0.1);
  EXPECT_FALSE(planner.is_walking());
}

TEST(GaitPlannerWalk, StandsAsAtTheStartAfterWalking)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  const ModelAngles first_stand = planner.next_tick().joints;
  walk_and_stop(planner, command(0.03, 0.01, 8.0), 4.0);

  ModelAngles stand;
  for (int tick = 0; tick < 125; ++tick) {
    stand = planner.next_tick().joints;
  }
  EXPECT_LT(max_difference(first_stand, stand).degree(), 1.0);
}

TEST(GaitPlannerWalk, CancelInTheAirPutsTheFootDownWithinTheVelocityLimit)
{
  const WalkConfig config = siber_config();
  GaitPlanner planner(config, ROBOT_MODEL_DIRECTORY);
  Walked walked;
  planner.start_walking(command(0.04, 0.0, 0.0));
  // half a single support after a landing the other foot is in the air
  while (walked.steps == 0 && walked.duration < MAX_WALK_SECONDS) {
    walk_tick(planner, walked);
  }
  walk_for(planner, config.timing.single_support_duration / 2.0, walked);

  planner.cancel_walking();
  ASSERT_FALSE(planner.is_walking());
  ASSERT_GT(planner.measure_stand().max_foot_error, 0.01);

  const double limit = config.robot.max_joint_velocity * CONTROL_PERIOD;
  ModelAngles previous = planner.joint_angles();
  double max_tick_change = 0.0;
  for (int tick = 0; tick < 250; ++tick) {
    const ModelAngles joints = planner.next_tick().joints;
    max_tick_change = std::max(max_tick_change, max_difference(previous, joints).radian());
    previous = joints;
  }
  EXPECT_LE(max_tick_change, limit * 1.01);

  const auto stand = planner.measure_stand();
  EXPECT_LT(stand.max_foot_error, 0.005);
  EXPECT_NEAR(stand.com_height, config.posture.walk_com_height, 0.005);
}

TEST(GaitPlannerWalk, StartingWhileWalkingThrows)
{
  GaitPlanner planner(siber_config(), ROBOT_MODEL_DIRECTORY);
  planner.start_walking(command(0.04, 0.0, 0.0));
  EXPECT_THROW(planner.start_walking(command(0.04, 0.0, 0.0)), std::logic_error);
}
