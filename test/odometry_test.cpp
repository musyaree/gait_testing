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

#include <optional>

#include "hokou/process/odometry.hpp"

using hokou::Odometry;
using hokou::OdometryCoefficients;
using hokou::StepDisplacement;

namespace
{

StepDisplacement forward_step(double forward, double turn_degree = 0.0)
{
  StepDisplacement step;
  step.forward = forward;
  step.turn = keisan::make_degree(turn_degree);
  return step;
}

}  // namespace

TEST(OdometryTracker, AccumulatesStepsInCentimeter)
{
  Odometry odometry(OdometryCoefficients{});
  odometry.add_step(forward_step(0.05), keisan::make_degree(0.0));
  const auto delta = odometry.add_step(forward_step(0.05), keisan::make_degree(0.0));

  EXPECT_NEAR(delta.x, 5.0, 1e-9);
  EXPECT_NEAR(odometry.position().x, 10.0, 1e-9);
  EXPECT_NEAR(odometry.position().y, 0.0, 1e-9);
}

TEST(OdometryTracker, ImuYawRotatesIntoTheField)
{
  Odometry odometry(OdometryCoefficients{});
  const auto delta = odometry.add_step(forward_step(0.06), keisan::make_degree(90.0));
  EXPECT_NEAR(delta.x, 0.0, 1e-9);
  EXPECT_NEAR(delta.y, 6.0, 1e-9);
}

TEST(OdometryTracker, WithoutImuIntegratesThePlannedTurn)
{
  Odometry odometry(OdometryCoefficients{});
  odometry.add_step(forward_step(0.0), keisan::make_degree(30.0));

  // A counterclockwise turn lowers the clockwise positive heading
  const auto delta = odometry.add_step(forward_step(0.06, 90.0), std::nullopt);
  EXPECT_NEAR(odometry.heading().degree(), -60.0, 1e-9);
  EXPECT_NEAR(delta.x, 3.0, 1e-9);
  EXPECT_NEAR(delta.y, -6.0 * std::sin(M_PI / 3.0), 1e-9);
}

TEST(OdometryTracker, ImuReplacesTheIntegratedHeadingWhenItReturns)
{
  Odometry odometry(OdometryCoefficients{});
  odometry.add_step(forward_step(0.0, 45.0), std::nullopt);
  odometry.add_step(forward_step(0.0), keisan::make_degree(10.0));
  EXPECT_NEAR(odometry.heading().degree(), 10.0, 1e-9);
}

TEST(OdometryTracker, SetPositionOverwrites)
{
  Odometry odometry(OdometryCoefficients{});
  odometry.add_step(forward_step(0.05), keisan::make_degree(0.0));
  odometry.set_position(keisan::Point2(200.0, 300.0));
  odometry.add_step(forward_step(0.05), keisan::make_degree(0.0));
  EXPECT_NEAR(odometry.position().x, 205.0, 1e-9);
  EXPECT_NEAR(odometry.position().y, 300.0, 1e-9);
}

TEST(OdometryTracker, NewCoefficientsApplyToLaterSteps)
{
  Odometry odometry(OdometryCoefficients{});
  OdometryCoefficients coefficients;
  coefficients.forward = 0.5;
  odometry.set_coefficients(coefficients);
  const auto delta = odometry.add_step(forward_step(0.04), keisan::make_degree(0.0));
  EXPECT_NEAR(delta.x, 2.0, 1e-9);
}
