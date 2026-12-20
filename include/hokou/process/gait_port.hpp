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

#ifndef HOKOU__PROCESS__GAIT_PORT_HPP_
#define HOKOU__PROCESS__GAIT_PORT_HPP_

#include <optional>

#include "hokou/process/walk_types.hpp"

namespace hokou
{

struct GaitTick
{
  ModelAngles joints;
  std::optional<StepTaken> landed_step;
  // the robot keeps the previous steps
  bool is_replan_failed = false;
};

class GaitPort
{
public:
  virtual ~GaitPort() = default;

  // advances one control period, standing when not walking
  virtual GaitTick next_tick() = 0;
  virtual void start_walking(const StepCommand & command) = 0;
  virtual void request_steps(const StepCommand & command) = 0;
  virtual void request_stop() = 0;
  // drops the plan and stands where the feet are now
  virtual void cancel_walking() = 0;
  virtual bool is_walking() const = 0;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__GAIT_PORT_HPP_
