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

#include <algorithm>
#include <string>

#include "tachimawari/joint/model/joint_id.hpp"

namespace hokou
{

using tachimawari::joint::JointId;

namespace
{

// another node moves the head
bool is_head_joint(uint8_t id)
{
  const auto & heads = JointId::head_ids;
  return std::find(heads.begin(), heads.end(), id) != heads.end();
}

}  // namespace

JointMapper::JointMapper(const JointsConfig & config)
: config(config)
{
}

ServoAngles JointMapper::to_servo(const ModelAngles & joints) const
{
  ModelAngles model = joints;
  for (const auto & arm : config.arms) {
    model[arm.first] = arm.second;
  }

  ServoAngles servos;
  for (const auto & joint : model) {
    const auto id = JointId::by_name.find(joint.first);
    if (id == JointId::by_name.end() || is_head_joint(id->second)) {
      continue;
    }

    servos[id->second] = offset_of(joint.first) + joint.second * direction_of(joint.first);
  }

  return servos;
}

keisan::Angle<double> JointMapper::offset_of(const std::string & joint_name) const
{
  const auto offset = config.offset.find(joint_name);
  return offset == config.offset.end() ? keisan::make_degree(0.0) : offset->second;
}

double JointMapper::direction_of(const std::string & joint_name) const
{
  const auto direction = config.direction.find(joint_name);
  return direction == config.direction.end() ? 1.0 : direction->second;
}

}  // namespace hokou
