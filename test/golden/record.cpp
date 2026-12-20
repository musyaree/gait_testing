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

// runs the real engine and gait through a fixed scenario and prints every output,
// so two builds can be compared tick by tick

#include <cstdio>
#include <memory>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "hokou/gait/gait_planner.hpp"
#include "hokou/process/walk_engine.hpp"

namespace
{

constexpr int TICKS = 2400;
// one servo never reports, to cover joints missing from the report
constexpr int SILENT_SERVO = 7;

hokou::ServoAngles current_pose()
{
  hokou::ServoAngles servos;
  for (int id = 1; id <= 20; ++id) {
    if (id != SILENT_SERVO) {
      servos[id] = keisan::make_degree((id % 2 ? 1.0 : -1.0) * 3.0 * id);
    }
  }
  return servos;
}

hokou::EngineInput scenario(int tick)
{
  hokou::EngineInput input;
  if (tick == 0 || tick == 2000) {
    input.current_servos = current_pose();
  }
  // the imu stops at tick 1500 so the planned turn is used after that
  if (tick % 3 == 0 && tick < 1500) {
    input.imu_yaw = keisan::make_degree(-0.02 * tick);
  }
  if (tick == 200) {
    input.request = hokou::WalkRequest{true, 20.0, -5.0, 6.0, false};
  }
  if (tick == 900) {
    input.request = hokou::WalkRequest{true, -10.0, 8.0, -4.0, false};
  }
  if (tick == 1300) {
    input.request = hokou::WalkRequest{false, -10.0, 8.0, -4.0, false};
  }
  // walks again before the stop has finished
  if (tick == 1340) {
    input.request = hokou::WalkRequest{true, 15.0, 0.0, 0.0, false};
  }
  if (tick == 1500) {
    input.request = hokou::WalkRequest{false, 0.0, 0.0, 0.0, false};
  }
  if (tick == 1900) {
    input.is_action_running = true;
  }
  if (tick == 2000) {
    input.is_action_running = false;
  }
  return input;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: record <config folder>\n");
    return 1;
  }

  const auto loaded = hokou::load_config_folder(argv[1]);
  if (!loaded.is_valid()) {
    for (const auto & error : loaded.errors) {
      std::fprintf(stderr, "config: %s\n", error.c_str());
    }
    return 1;
  }

  const auto robot_model_directory = ament_index_cpp::get_package_share_directory("robot_model");
  hokou::WalkEngine engine(
    loaded.config, std::make_unique<hokou::GaitPlanner>(loaded.config, robot_model_directory));

  for (int tick = 0; tick < TICKS; ++tick) {
    const auto output = engine.tick(scenario(tick));
    std::printf(
      "%d s%d r%d c%d m%d d%.9f,%.9f o%.9f,%.9f a%.9f,%.9f,%.9f", tick,
      static_cast<int>(output.state), output.status.is_running, output.is_command_clamped,
      output.is_imu_missing, output.delta_position.x, output.delta_position.y,
      output.status.odometry.x, output.status.odometry.y, output.status.amplitude.x,
      output.status.amplitude.y, output.status.amplitude.a);
    if (output.servos.has_value()) {
      for (const auto & [id, angle] : *output.servos) {
        std::printf(" %d:%.9f", id, angle.degree());
      }
    }
    std::printf("\n");
  }
  return 0;
}
