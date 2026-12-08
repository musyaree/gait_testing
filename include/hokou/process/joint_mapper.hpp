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

#ifndef HOKOU__PROCESS__JOINT_MAPPER_HPP_
#define HOKOU__PROCESS__JOINT_MAPPER_HPP_

#include <cstdint>
#include <map>
#include <string>

#include "hokou/config/walk_config.hpp"

namespace hokou
{

using ServoDegrees = std::map<uint8_t, double>;
using ModelRadians = std::map<std::string, double>;

struct LimitedServos
{
  ServoDegrees servos;
  bool is_limited = false;
};

// Maps model joint names in radian to servo ids in degree: servo = offset + direction * model
class JointMapper
{
public:
  explicit JointMapper(const JointsConfig & config);

  // Arms take their configured angle, joints unknown to tachimawari are skipped
  ServoDegrees to_servo(const ModelRadians & joint_radians) const;

  ModelRadians to_model(const ServoDegrees & servo_degrees) const;

  // Ids without a previous value pass through unchanged
  static LimitedServos limit_rate(
    const ServoDegrees & previous, const ServoDegrees & target, double max_step);

private:
  double offset_of(const std::string & joint_name) const;
  double direction_of(const std::string & joint_name) const;

  JointsConfig config;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__JOINT_MAPPER_HPP_
