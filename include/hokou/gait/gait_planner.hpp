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


#ifndef HOKOU__GAIT__GAIT_PLANNER_HPP_
#define HOKOU__GAIT__GAIT_PLANNER_HPP_

#include <memory>
#include <optional>
#include <string>

#include "hokou/config/walk_config.hpp"
#include "hokou/process/gait_port.hpp"
#include "hokou/process/joint_mapper.hpp"
#include "hokou/process/walk_types.hpp"
#include "keisan/angle/angle.hpp"

namespace hokou
{

// lets tests check where the stand pose ended up
struct StandMeasure
{
  // com relative to the middle of the feet, x forward and y to the left
  double com_forward = 0.0;
  double com_lateral = 0.0;
  double com_height = 0.0;
  keisan::Angle<double> trunk_pitch;
  double max_foot_error = 0.0;
};

// the only class that uses placo, so the rest stays testable without it
class GaitPlanner : public GaitPort
{
public:
  // throws when the urdf cannot be loaded or the stand pose is unusable
  GaitPlanner(
    const WalkConfig & config, const std::string & robot_model_directory);
  ~GaitPlanner() override;

  GaitPlanner(const GaitPlanner &) = delete;
  GaitPlanner & operator=(const GaitPlanner &) = delete;

  // holds the stand once the trajectory has finished
  GaitTick next_tick() override;

  // plans from where the feet are, starting with both feet down
  void start_walking(const StepCommand & command) override;
  // takes effect at the next replan, which only happens on one foot
  void request_steps(const StepCommand & command) override;
  // ends the plan with one step in place
  void request_stop() override;
  // the swing foot is put down where it is
  void cancel_walking() override;

  bool is_walking() const override;

  ModelAngles joint_angles() const;
  StandMeasure measure_stand() const;

private:
  // keeps placo out of this header
  struct Internals;
  std::unique_ptr<Internals> internals;
};

}  // namespace hokou

#endif  // HOKOU__GAIT__GAIT_PLANNER_HPP_
