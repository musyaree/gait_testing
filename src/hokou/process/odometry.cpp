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

#include "hokou/process/odometry.hpp"

#include <optional>

namespace hokou
{

namespace
{

constexpr double METER_TO_CENTIMETER = 100.0;

}  // namespace

Odometry::Odometry(const OdometryConfig & coefficients)
: coefficients(coefficients), current_position(0.0, 0.0), current_heading(keisan::make_degree(0.0))
{
}

void Odometry::set_heading(const keisan::Angle<double> & yaw) { current_heading = yaw; }

keisan::Point2 Odometry::add_step(const StepTaken & step, bool is_imu_fresh)
{
  if (!is_imu_fresh) {
    // the planned turn is counterclockwise positive, the heading clockwise positive
    current_heading = (current_heading - step.turn).normalize();
  }

  const double forward =
    step.forward * METER_TO_CENTIMETER *
    (step.forward >= 0.0 ? coefficients.forward : coefficients.backward);
  const double left =
    step.lateral * METER_TO_CENTIMETER *
    (step.lateral >= 0.0 ? coefficients.left : coefficients.right);

  // the trunk has y to the left while the field has y to the right
  const keisan::Point2 delta = keisan::Point2(forward, -left).rotate(current_heading);
  current_position += delta;

  return delta;
}

void Odometry::set_position(const keisan::Point2 & position) { current_position = position; }

void Odometry::set_coefficients(const OdometryConfig & coefficients)
{
  this->coefficients = coefficients;
}

const keisan::Point2 & Odometry::position() const { return current_position; }

keisan::Angle<double> Odometry::heading() const { return current_heading; }

}  // namespace hokou
