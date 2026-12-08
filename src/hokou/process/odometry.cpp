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

Odometry::Odometry(const OdometryCoefficients & coefficients)
: coefficients(coefficients), current_position(0.0, 0.0), current_heading(keisan::make_degree(0.0))
{
}

keisan::Point2 Odometry::add_step(
  const StepDisplacement & step, const std::optional<keisan::Angle<double>> & imu_yaw)
{
  if (imu_yaw) {
    current_heading = *imu_yaw;
  } else {
    // The planned turn is counterclockwise positive while the heading is clockwise positive
    current_heading = (current_heading - step.turn).normalize();
  }

  const Displacement displacement =
    footstep_displacement(step.forward, step.lateral, coefficients, current_heading.radian());

  const keisan::Point2 delta(displacement.x, displacement.y);
  current_position.x += delta.x;
  current_position.y += delta.y;

  return delta;
}

void Odometry::set_position(const keisan::Point2 & position) { current_position = position; }

void Odometry::set_coefficients(const OdometryCoefficients & coefficients)
{
  this->coefficients = coefficients;
}

const keisan::Point2 & Odometry::position() const { return current_position; }

keisan::Angle<double> Odometry::heading() const { return current_heading; }

}  // namespace hokou
