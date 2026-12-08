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

#include "hokou/process/joint_mapper.hpp"

#include <string>

#include "hokou/process/conversion.hpp"
#include "tachimawari/joint/model/joint_id.hpp"

namespace hokou
{

using tachimawari::joint::JointId;

JointMapper::JointMapper(const JointsConfig & config)
: config(config)
{
}

ServoDegrees JointMapper::to_servo(const ModelRadians & joint_radians) const
{
  ModelRadians model = joint_radians;
  for (const auto & arm : config.arms) {
    model[arm.first] = arm.second.radian();
  }

  ServoDegrees servos;
  for (const auto & joint : model) {
    const auto id = JointId::by_name.find(joint.first);
    if (id == JointId::by_name.end()) {
      continue;
    }

    servos[id->second] =
      servo_angle_degree(joint.second, direction_of(joint.first), offset_of(joint.first));
  }

  return servos;
}

ModelRadians JointMapper::to_model(const ServoDegrees & servo_degrees) const
{
  ModelRadians model;
  for (const auto & servo : servo_degrees) {
    const auto name = JointId::by_id.find(servo.first);
    if (name == JointId::by_id.end()) {
      continue;
    }

    model[name->second] =
      model_angle_radian(servo.second, direction_of(name->second), offset_of(name->second));
  }

  return model;
}

LimitedServos JointMapper::limit_rate(
  const ServoDegrees & previous, const ServoDegrees & target, double max_step)
{
  LimitedServos result;
  for (const auto & servo : target) {
    const auto last = previous.find(servo.first);
    if (last == previous.end()) {
      result.servos[servo.first] = servo.second;
      continue;
    }

    const LimitedStep step = limit_step(servo.second, last->second, max_step);
    result.servos[servo.first] = step.value;
    result.is_limited |= step.limited;
  }

  return result;
}

double JointMapper::offset_of(const std::string & joint_name) const
{
  const auto offset = config.offset.find(joint_name);
  return offset == config.offset.end() ? 0.0 : offset->second.degree();
}

double JointMapper::direction_of(const std::string & joint_name) const
{
  const auto direction = config.direction.find(joint_name);
  return direction == config.direction.end() ? 1.0 : direction->second;
}

}  // namespace hokou
