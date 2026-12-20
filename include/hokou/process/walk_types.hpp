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

#include <cstdint>
#include <map>
#include <string>

#include "keisan/angle/angle.hpp"

namespace hokou
{

// one value for the timer, the solver and the trajectory so they never disagree
constexpr double CONTROL_PERIOD = 0.008;

// joint name to angle, with the zero and sign of the model
using ModelAngles = std::map<std::string, keisan::Angle<double>>;
// servo id to angle, after the offset and direction of the real servo
using ServoAngles = std::map<uint8_t, keisan::Angle<double>>;

// x forward and y to the left in meter, turn counterclockwise
struct StepCommand
{
  double forward = 0.0;
  double lateral = 0.0;
  keisan::Angle<double> turn = keisan::make_degree(0.0);

  bool is_zero() const { return forward == 0.0 && lateral == 0.0 && turn.degree() == 0.0; }
};

// how far the middle of the feet moved since the previous landing, same frame as StepCommand
struct StepTaken
{
  double forward = 0.0;
  double lateral = 0.0;
  keisan::Angle<double> turn = keisan::make_degree(0.0);
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__WALK_TYPES_HPP_
