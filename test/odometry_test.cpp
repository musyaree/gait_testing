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
#include <optional>

#include "hokou/process/odometry.hpp"

using hokou::Odometry;
using hokou::OdometryConfig;
using hokou::StepTaken;

namespace
{

StepTaken forward_step(double forward, double turn_degree = 0.0)
{
  StepTaken step;
  step.forward = forward;
  step.turn = keisan::make_degree(turn_degree);
  return step;
}

StepTaken step_of(double forward, double lateral)
{
  StepTaken step;
  step.forward = forward;
  step.lateral = lateral;
  return step;
}

keisan::Point2 delta_of(
  const StepTaken & step, const OdometryConfig & coefficients = {},
  double yaw_degree = 0.0)
{
  Odometry odometry(coefficients);
  odometry.set_heading(keisan::make_degree(yaw_degree));
  return odometry.add_step(step, true);
}

}  // namespace

TEST(Odometry, AccumulatesStepsInCentimeter)
{
  Odometry odometry(OdometryConfig{});
  odometry.add_step(forward_step(0.05), true);
  const auto delta = odometry.add_step(forward_step(0.05), true);

  EXPECT_NEAR(delta.x, 5.0, 1e-9);
  EXPECT_NEAR(odometry.position().x, 10.0, 1e-9);
  EXPECT_NEAR(odometry.position().y, 0.0, 1e-9);
}

TEST(Odometry, LeftStepBecomesNegativeFieldY)
{
  const auto delta = delta_of(step_of(0.0, 0.02));
  EXPECT_NEAR(delta.x, 0.0, 1e-9);
  EXPECT_NEAR(delta.y, -2.0, 1e-9);
}

TEST(Odometry, CoefficientDependsOnTheDirection)
{
  OdometryConfig coefficients;
  coefficients.forward = 2.0;
  coefficients.backward = 3.0;
  coefficients.left = 4.0;
  coefficients.right = 5.0;

  EXPECT_NEAR(delta_of(step_of(0.01, 0.0), coefficients).x, 2.0, 1e-9);
  EXPECT_NEAR(delta_of(step_of(-0.01, 0.0), coefficients).x, -3.0, 1e-9);
  EXPECT_NEAR(delta_of(step_of(0.0, 0.01), coefficients).y, -4.0, 1e-9);
  EXPECT_NEAR(delta_of(step_of(0.0, -0.01), coefficients).y, 5.0, 1e-9);
}

TEST(Odometry, RotationKeepsTheDistance)
{
  const auto delta = delta_of(step_of(0.05, 0.03), {}, 40.0);
  EXPECT_NEAR(delta.magnitude(), std::hypot(5.0, 3.0), 1e-9);
}

TEST(Odometry, ImuYawRotatesIntoTheField)
{
  Odometry odometry(OdometryConfig{});
  odometry.set_heading(keisan::make_degree(90.0));
  const auto delta = odometry.add_step(forward_step(0.06), true);
  EXPECT_NEAR(delta.x, 0.0, 1e-9);
  EXPECT_NEAR(delta.y, 6.0, 1e-9);
}

TEST(Odometry, WithoutImuIntegratesThePlannedTurn)
{
  Odometry odometry(OdometryConfig{});
  odometry.set_heading(keisan::make_degree(30.0));

  // a counterclockwise turn lowers the clockwise positive heading
  const auto delta = odometry.add_step(forward_step(0.06, 90.0), false);
  EXPECT_NEAR(odometry.heading().degree(), -60.0, 1e-9);
  EXPECT_NEAR(delta.x, 3.0, 1e-9);
  EXPECT_NEAR(delta.y, -6.0 * keisan::make_degree(60.0).sin(), 1e-9);
}

TEST(Odometry, ImuReplacesTheIntegratedHeadingWhenItReturns)
{
  Odometry odometry(OdometryConfig{});
  odometry.add_step(forward_step(0.0, 45.0), false);
  odometry.set_heading(keisan::make_degree(10.0));
  odometry.add_step(forward_step(0.0), true);
  EXPECT_NEAR(odometry.heading().degree(), 10.0, 1e-9);
}

TEST(Odometry, SetPositionOverwrites)
{
  Odometry odometry(OdometryConfig{});
  odometry.add_step(forward_step(0.05), true);
  odometry.set_position(keisan::Point2(200.0, 300.0));
  odometry.add_step(forward_step(0.05), true);
  EXPECT_NEAR(odometry.position().x, 205.0, 1e-9);
  EXPECT_NEAR(odometry.position().y, 300.0, 1e-9);
}

TEST(Odometry, NewCoefficientsApplyToLaterSteps)
{
  Odometry odometry(OdometryConfig{});
  OdometryConfig coefficients;
  coefficients.forward = 0.5;
  odometry.set_coefficients(coefficients);
  const auto delta = odometry.add_step(forward_step(0.04), true);
  EXPECT_NEAR(delta.x, 2.0, 1e-9);
}
