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

// x and y in millimeter, a is half the turn in radian
struct WalkAmplitude
{
  double x = 0.0;
  double y = 0.0;
  double a = 0.0;
};

class CommandShaper
{
public:
  CommandShaper(const CommandConfig & command, const LimitsConfig & limits, double step_duration);

  // x_move and y_move in millimeter, a_move in degree, positive turns left
  ShapedCommand amplitude_to_step(double x_move, double y_move, double a_move, bool aim_on) const;

  // changes by at most the configured change, so speed grows step by step
  StepCommand command_toward(const StepCommand & previous, const StepCommand & target) const;

  // inverse of amplitude_to_step, for walking/status
  WalkAmplitude step_to_amplitude(const StepCommand & step) const;

private:
  CommandConfig command;
  LimitsConfig limits;
  double step_duration;
};

}  // namespace hokou

#endif  // HOKOU__PROCESS__COMMAND_SHAPER_HPP_
