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

#ifndef HOKOU__PROCESS__STAND_EASE_HPP_
#define HOKOU__PROCESS__STAND_EASE_HPP_

#include <cstdint>

#include "hokou/process/walk_types.hpp"
#include "keisan/angle/angle.hpp"

namespace hokou
{

struct JointGap
{
  uint8_t id = 0;
  keisan::Angle<double> angle = keisan::make_degree(0.0);
};

// moves the servos from where they were to the stand pose over a fixed time
class StandEase
{
public:
  // duration in seconds, a start closer than directly_within goes to the stand at once
  StandEase(
    const ServoAngles & start, const ServoAngles & stand, double duration,
    const keisan::Angle<double> & directly_within);

  // the stand may move while easing, so it is given every tick
  ServoAngles next_goal(const ServoAngles & stand);

  // compared with the latest stand, the speed limit may hold the output back after the duration
  bool is_reached(const ServoAngles & output) const;

  bool is_direct() const;
  JointGap largest_gap() const;

private:
  ServoAngles start;
  ServoAngles last_stand;
  JointGap gap;
  double total_ticks;
  int ticks = 0;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__STAND_EASE_HPP_
