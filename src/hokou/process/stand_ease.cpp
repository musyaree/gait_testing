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

#include "hokou/process/stand_ease.hpp"

#include <algorithm>
#include <cmath>

#include "keisan/angle/angle.hpp"

namespace hokou
{

namespace
{

const auto STAND_TOLERANCE = keisan::make_degree(0.5);

// cosine ease so every joint starts and stops at rest and all arrive together
ServoAngles ease_toward(const ServoAngles & start, const ServoAngles & target, double progress)
{
  const auto phase = keisan::make_degree(180.0 * std::clamp(progress, 0.0, 1.0));
  const double weight = (1.0 - phase.cos()) / 2.0;
  ServoAngles result;
  for (const auto & [id, angle] : target) {
    const auto from = start.find(id);
    result[id] = from == start.end() ? angle : from->second + (angle - from->second) * weight;
  }
  return result;
}

JointGap largest_difference(const ServoAngles & servos, const ServoAngles & target)
{
  JointGap result;
  for (const auto & [id, angle] : target) {
    const auto servo = servos.find(id);
    if (servo == servos.end()) {
      continue;
    }

    const double difference = std::fabs((servo->second - angle).degree());
    if (difference > result.angle.degree()) {
      result = {id, keisan::make_degree(difference)};
    }
  }
  return result;
}

}  // namespace

StandEase::StandEase(
  const ServoAngles & start, const ServoAngles & stand, double duration,
  const keisan::Angle<double> & directly_within)
: start(start),
  last_stand(stand),
  gap(largest_difference(start, stand)),
  total_ticks(duration / CONTROL_PERIOD)
{
  // a small gap needs no ease, the joint speed limit still applies
  if (gap.angle < directly_within) {
    total_ticks = 0.0;
  }
}

ServoAngles StandEase::next_goal(const ServoAngles & stand)
{
  ticks += 1;
  last_stand = stand;
  return ease_toward(start, stand, is_direct() ? 1.0 : ticks / total_ticks);
}

bool StandEase::is_reached(const ServoAngles & output) const
{
  return ticks >= total_ticks && largest_difference(output, last_stand).angle < STAND_TOLERANCE;
}

bool StandEase::is_direct() const { return total_ticks <= 0.0; }

JointGap StandEase::largest_gap() const { return gap; }

}  // namespace hokou
