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

#include <vector>

#include "hokou/process/walk_state.hpp"

using hokou::GaitAction;
using hokou::next_transition;
using hokou::WalkEvents;
using hokou::WalkState;

namespace
{

const std::vector<WalkState> ALL_STATES = {
  WalkState::Initializing, WalkState::Standing, WalkState::Walking, WalkState::Stopping,
  WalkState::Suspended};

WalkEvents walk_request()
{
  WalkEvents events;
  events.is_run_requested = true;
  events.is_command_zero = false;
  return events;
}

void expect_transition(
  WalkState state, const WalkEvents & events, WalkState next, GaitAction action)
{
  const auto transition = next_transition(state, events);
  EXPECT_EQ(transition.next, next);
  EXPECT_EQ(transition.action, action);
}

}  // namespace

TEST(WalkState, ActionSuspendsEveryState)
{
  WalkEvents events = walk_request();
  events.is_action_running = true;
  events.has_failed = true;

  for (const auto state : ALL_STATES) {
    const auto expected =
      state == WalkState::Suspended ? GaitAction::None : GaitAction::Suspend;
    expect_transition(state, events, WalkState::Suspended, expected);
  }
}

TEST(WalkState, ResumeSeedsFromTheMeasuredPose)
{
  expect_transition(WalkState::Suspended, WalkEvents(), WalkState::Initializing, GaitAction::Seed);
}

TEST(WalkState, InitializingWaitsForTheStandPose)
{
  expect_transition(
    WalkState::Initializing, walk_request(), WalkState::Initializing, GaitAction::None);

  WalkEvents events;
  events.is_stand_reached = true;
  expect_transition(WalkState::Initializing, events, WalkState::Standing, GaitAction::None);
}

TEST(WalkState, StandingStartsOnlyOnANonZeroRunRequest)
{
  expect_transition(WalkState::Standing, walk_request(), WalkState::Walking, GaitAction::Start);

  WalkEvents zero = walk_request();
  zero.is_command_zero = true;
  expect_transition(WalkState::Standing, zero, WalkState::Standing, GaitAction::None);

  WalkEvents not_running = walk_request();
  not_running.is_run_requested = false;
  expect_transition(WalkState::Standing, not_running, WalkState::Standing, GaitAction::None);
}

TEST(WalkState, WalkingRequestsStepsWhenTheCommandChanges)
{
  WalkEvents events = walk_request();
  expect_transition(WalkState::Walking, events, WalkState::Walking, GaitAction::None);

  events.is_command_changed = true;
  expect_transition(WalkState::Walking, events, WalkState::Walking, GaitAction::Request);
}

TEST(WalkState, WalkingStopsOnStopOrZeroCommand)
{
  WalkEvents stop = walk_request();
  stop.is_run_requested = false;
  expect_transition(WalkState::Walking, stop, WalkState::Stopping, GaitAction::Stop);

  WalkEvents zero = walk_request();
  zero.is_command_zero = true;
  expect_transition(WalkState::Walking, zero, WalkState::Stopping, GaitAction::Stop);
}

TEST(WalkState, WalkingStandsWhenThePlanRunsOut)
{
  WalkEvents events = walk_request();
  events.is_trajectory_finished = true;
  expect_transition(WalkState::Walking, events, WalkState::Standing, GaitAction::None);
}

TEST(WalkState, FailureReseedsAndWinsOverOtherEvents)
{
  WalkEvents events = walk_request();
  events.has_failed = true;
  events.is_trajectory_finished = true;
  events.is_command_changed = true;

  expect_transition(WalkState::Walking, events, WalkState::Initializing, GaitAction::Seed);
  expect_transition(WalkState::Stopping, events, WalkState::Initializing, GaitAction::Seed);
}

TEST(WalkState, StoppingCanResumeWalking)
{
  expect_transition(WalkState::Stopping, walk_request(), WalkState::Walking, GaitAction::Request);
}

TEST(WalkState, StoppingEndsInStanding)
{
  WalkEvents events;
  events.is_trajectory_finished = true;
  expect_transition(WalkState::Stopping, events, WalkState::Standing, GaitAction::None);

  // A finished plan cannot take new steps, so walking restarts from Standing
  WalkEvents walking = walk_request();
  walking.is_trajectory_finished = true;
  expect_transition(WalkState::Stopping, walking, WalkState::Standing, GaitAction::None);
}

TEST(WalkState, StoppingWaitsWhileThePlanRuns)
{
  expect_transition(WalkState::Stopping, WalkEvents(), WalkState::Stopping, GaitAction::None);
}
