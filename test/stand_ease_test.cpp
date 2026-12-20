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

#include "hokou/process/stand_ease.hpp"
#include "keisan/angle/angle.hpp"

using hokou::ServoAngles;
using hokou::StandEase;

namespace
{

// ten ticks
constexpr double DURATION = 0.08;
constexpr int DURATION_TICKS = 10;
constexpr uint8_t RIGHT_KNEE = 13;
constexpr uint8_t LEFT_KNEE = 14;

ServoAngles knees(double right, double left)
{
  return {{RIGHT_KNEE, keisan::make_degree(right)}, {LEFT_KNEE, keisan::make_degree(left)}};
}

// a zero threshold always eases
StandEase eased(const ServoAngles & start, const ServoAngles & stand)
{
  return StandEase(start, stand, DURATION, keisan::make_degree(0.0));
}

ServoAngles goal_after(StandEase & ease, const ServoAngles & stand, int ticks)
{
  ServoAngles goal;
  for (int tick = 0; tick < ticks; ++tick) {
    goal = ease.next_goal(stand);
  }
  return goal;
}

}  // namespace

TEST(StandEase, FirstGoalBarelyMoves)
{
  StandEase ease = eased(knees(0.0, 0.0), knees(40.0, 40.0));
  const auto goal = ease.next_goal(knees(40.0, 40.0));
  EXPECT_GT(goal.at(RIGHT_KNEE).degree(), 0.0);
  EXPECT_LT(goal.at(RIGHT_KNEE).degree(), 1.0);
}

TEST(StandEase, HalfwayIsHalfway)
{
  StandEase ease = eased(knees(0.0, 0.0), knees(40.0, 40.0));
  const auto goal = goal_after(ease, knees(40.0, 40.0), DURATION_TICKS / 2);
  EXPECT_NEAR(goal.at(RIGHT_KNEE).degree(), 20.0, 1e-9);
}

TEST(StandEase, ArrivesExactlyAtTheEnd)
{
  StandEase ease = eased(knees(0.0, 0.0), knees(40.0, 40.0));
  const auto goal = goal_after(ease, knees(40.0, 40.0), DURATION_TICKS);
  EXPECT_NEAR(goal.at(RIGHT_KNEE).degree(), 40.0, 1e-9);
}

TEST(StandEase, AllJointsArriveTogether)
{
  const auto stand = knees(40.0, 40.0);
  StandEase ease = eased(knees(0.0, 30.0), stand);
  for (int tick = 1; tick <= DURATION_TICKS; ++tick) {
    const auto goal = ease.next_goal(stand);
    const double right_part = goal.at(RIGHT_KNEE).degree() / 40.0;
    const double left_part = (goal.at(LEFT_KNEE).degree() - 30.0) / 10.0;
    EXPECT_NEAR(right_part, left_part, 1e-9) << "tick " << tick;
  }
}

TEST(StandEase, MissingJointsGoStraightToTheStand)
{
  StandEase ease = eased({{RIGHT_KNEE, keisan::make_degree(0.0)}}, knees(40.0, 25.0));
  const auto goal = ease.next_goal(knees(40.0, 25.0));
  EXPECT_DOUBLE_EQ(goal.at(LEFT_KNEE).degree(), 25.0);
}

TEST(StandEase, NotReachedBeforeTheDuration)
{
  const auto stand = knees(40.0, 40.0);
  StandEase ease = eased(stand, stand);
  goal_after(ease, stand, DURATION_TICKS - 1);
  EXPECT_FALSE(ease.is_reached(stand));
  ease.next_goal(stand);
  EXPECT_TRUE(ease.is_reached(stand));
}

TEST(StandEase, NotReachedWhenOneServoIsFar)
{
  const auto stand = knees(40.0, 40.0);
  StandEase ease = eased(knees(0.0, 0.0), stand);
  goal_after(ease, stand, DURATION_TICKS);
  EXPECT_FALSE(ease.is_reached(knees(40.0, 39.0)));
  EXPECT_TRUE(ease.is_reached(knees(40.0, 39.8)));
}

TEST(StandEase, FollowsAStandThatMoves)
{
  StandEase ease = eased(knees(0.0, 0.0), knees(40.0, 40.0));
  goal_after(ease, knees(40.0, 40.0), DURATION_TICKS / 2);
  const auto goal = ease.next_goal(knees(60.0, 60.0));
  EXPECT_GT(goal.at(RIGHT_KNEE).degree(), 30.0);
  const auto end = goal_after(ease, knees(60.0, 60.0), DURATION_TICKS);
  EXPECT_NEAR(end.at(RIGHT_KNEE).degree(), 60.0, 1e-9);
}

TEST(StandEase, GoesStraightToACloseStand)
{
  const auto stand = knees(40.0, 40.0);
  StandEase ease(knees(37.0, 41.0), stand, DURATION, keisan::make_degree(5.0));
  EXPECT_TRUE(ease.is_direct());
  const auto goal = ease.next_goal(stand);
  EXPECT_DOUBLE_EQ(goal.at(RIGHT_KNEE).degree(), 40.0);
  EXPECT_TRUE(ease.is_reached(stand));
}

TEST(StandEase, EasesWhenOneJointIsFar)
{
  StandEase ease(knees(40.0, 30.0), knees(40.0, 40.0), DURATION, keisan::make_degree(5.0));
  EXPECT_FALSE(ease.is_direct());
  EXPECT_EQ(ease.largest_gap().id, LEFT_KNEE);
  EXPECT_DOUBLE_EQ(ease.largest_gap().angle.degree(), 10.0);
}

TEST(StandEase, ZeroThresholdAlwaysEases)
{
  const auto stand = knees(40.0, 40.0);
  EXPECT_FALSE(StandEase(stand, stand, DURATION, keisan::make_degree(0.0)).is_direct());
}
