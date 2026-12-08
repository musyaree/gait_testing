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

#include <hokou/process/conversion.hpp>
#include <gtest/gtest.h>

#include <cmath>

using hokou::footstep_displacement;
using hokou::limit_step;
using hokou::model_angle_radian;
using hokou::OdometryCoefficients;
using hokou::servo_angle_degree;

constexpr double half_pi = M_PI / 2.0;

TEST(ServoAngle, IdentityConvertsRadianToDegree)
{
  EXPECT_NEAR(servo_angle_degree(half_pi, 1.0, 0.0), 90.0, 1e-9);
}

TEST(ServoAngle, NegativeDirectionFlipsSign)
{
  EXPECT_NEAR(servo_angle_degree(half_pi, -1.0, 0.0), -90.0, 1e-9);
}

TEST(ServoAngle, OffsetIsAddedAfterDirection)
{
  EXPECT_NEAR(servo_angle_degree(half_pi, -1.0, 10.0), -80.0, 1e-9);
}

TEST(ServoAngle, ZeroModelAngleGivesOffset)
{
  EXPECT_NEAR(servo_angle_degree(0.0, -1.0, 5.0), 5.0, 1e-9);
}

TEST(LimitStep, SmallChangeIsKept)
{
  const auto step = limit_step(11.0, 10.0, 2.0);
  EXPECT_DOUBLE_EQ(step.value, 11.0);
  EXPECT_FALSE(step.limited);
}

TEST(LimitStep, ExactlyMaxStepIsNotLimited)
{
  const auto step = limit_step(12.0, 10.0, 2.0);
  EXPECT_DOUBLE_EQ(step.value, 12.0);
  EXPECT_FALSE(step.limited);
}

TEST(LimitStep, LargeIncreaseIsClamped)
{
  const auto step = limit_step(30.0, 10.0, 2.0);
  EXPECT_DOUBLE_EQ(step.value, 12.0);
  EXPECT_TRUE(step.limited);
}

TEST(LimitStep, LargeDecreaseIsClamped)
{
  const auto step = limit_step(-30.0, 10.0, 2.0);
  EXPECT_DOUBLE_EQ(step.value, 8.0);
  EXPECT_TRUE(step.limited);
}

TEST(FootstepDisplacement, ForwardStepIsInCentimeter)
{
  const auto step = footstep_displacement(0.06, 0.0, OdometryCoefficients{}, 0.0);
  EXPECT_NEAR(step.x, 6.0, 1e-9);
  EXPECT_NEAR(step.y, 0.0, 1e-9);
}

TEST(FootstepDisplacement, LeftMovementBecomesNegativeFieldY)
{
  const auto step = footstep_displacement(0.0, 0.02, OdometryCoefficients{}, 0.0);
  EXPECT_NEAR(step.x, 0.0, 1e-9);
  EXPECT_NEAR(step.y, -2.0, 1e-9);
}

TEST(FootstepDisplacement, CoefficientDependsOnDirection)
{
  OdometryCoefficients coefficients;
  coefficients.forward = 2.0;
  coefficients.backward = 3.0;
  coefficients.left = 4.0;
  coefficients.right = 5.0;

  EXPECT_NEAR(footstep_displacement(0.01, 0.0, coefficients, 0.0).x, 2.0, 1e-9);
  EXPECT_NEAR(footstep_displacement(-0.01, 0.0, coefficients, 0.0).x, -3.0, 1e-9);
  EXPECT_NEAR(footstep_displacement(0.0, 0.01, coefficients, 0.0).y, -4.0, 1e-9);
  EXPECT_NEAR(footstep_displacement(0.0, -0.01, coefficients, 0.0).y, 5.0, 1e-9);
}

TEST(FootstepDisplacement, YawRotatesTheDisplacementIntoTheField)
{
  const auto step = footstep_displacement(0.06, 0.0, OdometryCoefficients{}, half_pi);
  EXPECT_NEAR(step.x, 0.0, 1e-9);
  EXPECT_NEAR(step.y, 6.0, 1e-9);
}

TEST(FootstepDisplacement, RotationKeepsTheDistance)
{
  const auto step = footstep_displacement(0.05, 0.03, OdometryCoefficients{}, 0.7);
  EXPECT_NEAR(std::hypot(step.x, step.y), std::hypot(5.0, 3.0), 1e-9);
}

TEST(ModelAngle, InvertsServoAngle)
{
  const double servo = servo_angle_degree(0.7, -1.0, 12.0);
  EXPECT_NEAR(model_angle_radian(servo, -1.0, 12.0), 0.7, 1e-12);
}
