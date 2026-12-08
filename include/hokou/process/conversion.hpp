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

#ifndef HOKOU__PROCESS__CONVERSION_HPP_
#define HOKOU__PROCESS__CONVERSION_HPP_

#include <cmath>

namespace hokou
{

// pure helpers copied from aruku_lipm conversion.hpp so they can be tested alone

// servo angle in degree from a model angle in radian
inline double servo_angle_degree(double model_radian, double direction, double offset_degree)
{
  constexpr double radian_to_degree = 180.0 / M_PI;
  return direction * model_radian * radian_to_degree + offset_degree;
}

// model angle in radian from a servo angle in degree, the inverse of servo_angle_degree
inline double model_angle_radian(double servo_degree, double direction, double offset_degree)
{
  constexpr double degree_to_radian = M_PI / 180.0;
  return (servo_degree - offset_degree) / direction * degree_to_radian;
}

struct LimitedStep
{
  double value;
  bool limited;
};

// move from the previous value toward the target by at most max_step
inline LimitedStep limit_step(double target, double previous, double max_step)
{
  const double delta = target - previous;
  if (std::fabs(delta) <= max_step) {
    return {target, false};
  }

  return {previous + std::copysign(max_step, delta), true};
}

struct OdometryCoefficients
{
  double forward = 1.0;
  double backward = 1.0;
  double left = 1.0;
  double right = 1.0;
};

struct Displacement
{
  double x;
  double y;
};

// trunk displacement over one footstep in meter to field displacement in centimeter
// the trunk frame has x forward and y to the left while the field has y to the right
// yaw rotates the result into the field
inline Displacement footstep_displacement(
  double forward_meter, double left_meter, const OdometryCoefficients & coefficients,
  double yaw_radian)
{
  const double dx =
    forward_meter * 100.0 * ((forward_meter >= 0.0) ? coefficients.forward : coefficients.backward);
  const double dy =
    -left_meter * 100.0 * ((left_meter >= 0.0) ? coefficients.left : coefficients.right);

  return {
    dx * std::cos(yaw_radian) - dy * std::sin(yaw_radian),
    dx * std::sin(yaw_radian) + dy * std::cos(yaw_radian)};
}

}  // namespace hokou

#endif  // HOKOU__PROCESS__CONVERSION_HPP_
