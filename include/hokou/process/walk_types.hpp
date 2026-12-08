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

#ifndef HOKOU__PROCESS__WALK_TYPES_HPP_
#define HOKOU__PROCESS__WALK_TYPES_HPP_

#include "keisan/angle/angle.hpp"

namespace hokou
{

// Shared by the node timer, the IK solver and the trajectory clock so they can never disagree
constexpr double CONTROL_PERIOD = 0.008;

// One footstep in the robot frame: x forward, y to the left, turn counterclockwise, in meter
struct StepCommand
{
  double forward = 0.0;
  double lateral = 0.0;
  keisan::Angle<double> turn = keisan::make_degree(0.0);

  bool is_zero() const;
};

// Trunk motion over one finished footstep, same frame and units as StepCommand
struct StepDisplacement
{
  double forward = 0.0;
  double lateral = 0.0;
  keisan::Angle<double> turn = keisan::make_degree(0.0);
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__WALK_TYPES_HPP_
