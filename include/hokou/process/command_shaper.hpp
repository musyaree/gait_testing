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

#ifndef HOKOU__PROCESS__COMMAND_SHAPER_HPP_
#define HOKOU__PROCESS__COMMAND_SHAPER_HPP_

#include "hokou/config/walk_config.hpp"
#include "hokou/process/walk_types.hpp"

namespace hokou
{

struct ShapedCommand
{
  StepCommand step;
  bool is_clamped = false;
};

// Turns aruku style set_walking values into one footstep of this engine
class CommandShaper
{
public:
  CommandShaper(const CommandConfig & command, const LimitsConfig & limits, double step_duration);

  // x_move and y_move are aruku amplitudes in mm, a_move is in degree, positive turns left
  ShapedCommand shape_command(double x_move, double y_move, double a_move, bool aim_on) const;

  // Moves from the previous step toward the target by at most max_step_change per step
  StepCommand limit_change(const StepCommand & previous, const StepCommand & target) const;

private:
  CommandConfig command;
  LimitsConfig limits;
  double step_duration;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__COMMAND_SHAPER_HPP_
