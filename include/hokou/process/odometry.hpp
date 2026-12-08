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

#ifndef HOKOU__PROCESS__ODOMETRY_HPP_
#define HOKOU__PROCESS__ODOMETRY_HPP_

#include <optional>

#include "hokou/process/conversion.hpp"
#include "hokou/process/walk_types.hpp"
#include "keisan/angle/angle.hpp"
#include "keisan/geometry/point_2.hpp"

namespace hokou
{

// Field position in centimeter with the same frame and topics as aruku
class Odometry
{
public:
  explicit Odometry(const OdometryCoefficients & coefficients);

  // imu_yaw is clockwise positive like kansei; without it the planned turn is integrated
  keisan::Point2 add_step(
    const StepDisplacement & step, const std::optional<keisan::Angle<double>> & imu_yaw);

  void set_position(const keisan::Point2 & position);
  void set_coefficients(const OdometryCoefficients & coefficients);

  const keisan::Point2 & position() const;
  keisan::Angle<double> heading() const;

private:
  OdometryCoefficients coefficients;
  keisan::Point2 current_position;
  keisan::Angle<double> current_heading;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__ODOMETRY_HPP_
