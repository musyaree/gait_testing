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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "hokou/process/walk_engine.hpp"
#include "tachimawari/joint/model/joint_id.hpp"

using hokou::EngineInput;
using hokou::EngineOutput;
using hokou::GaitPort;
using hokou::GaitTick;
using hokou::ModelAngles;
using hokou::ServoAngles;
using hokou::StepCommand;
using hokou::StepTaken;
using hokou::WalkConfig;
using hokou::WalkEngine;
using hokou::WalkRequest;
using hokou::WalkState;

namespace
{

using tachimawari::joint::JointId;

constexpr uint8_t RIGHT_KNEE = JointId::RIGHT_KNEE;
constexpr uint8_t LEFT_KNEE = JointId::LEFT_KNEE;
constexpr uint8_t NECK_YAW = JointId::NECK_YAW;

struct GaitLog
{
  int starts = 0;
  int stops = 0;
  int cancels = 0;
  std::optional<StepCommand> started;
  std::vector<StepCommand> requests;
  bool is_walking = false;
  std::optional<StepTaken> next_step;
  // the next poses that throw
  int failing_poses = 0;
  bool is_start_failing = false;
  bool is_replan_failed = false;
};

// stands with the knees at plus and minus one radian and records every call
class FakeGait : public GaitPort
{
public:
  explicit FakeGait(GaitLog & log) : log(log) {}

  GaitTick next_tick() override
  {
    GaitTick tick;
    tick.joints = pose();
    tick.landed_step = log.next_step;
    tick.is_replan_failed = log.is_replan_failed;
    log.next_step.reset();
    log.is_replan_failed = false;
    return tick;
  }
  void start_walking(const StepCommand & command) override
  {
    if (log.is_start_failing) {
      throw std::runtime_error("plan failed");
    }
    log.starts += 1;
    log.started = command;
    log.is_walking = true;
  }
  void request_steps(const StepCommand & command) override { log.requests.push_back(command); }
  void request_stop() override { log.stops += 1; }
  void cancel_walking() override
  {
    log.cancels += 1;
    log.is_walking = false;
  }
  bool is_walking() const override { return log.is_walking; }

private:
  ModelAngles pose()
  {
    if (log.failing_poses > 0) {
      log.failing_poses -= 1;
      throw std::runtime_error("qp failed");
    }
    return {
      {"left_knee", keisan::make_radian(-1.0)},
      {"right_knee", keisan::make_radian(1.0)},
      {"neck_yaw", keisan::make_radian(0.2)}};
  }

  GaitLog & log;
};

const double STAND_KNEE = keisan::make_radian(1.0).degree();

const auto MAX_STEP = keisan::make_degree(2.0);

ServoAngles servos(const std::map<uint8_t, double> & degrees)
{
  ServoAngles result;
  for (const auto & [id, degree] : degrees) {
    result[id] = keisan::make_degree(degree);
  }
  return result;
}

ServoAngles knees(double left, double right)
{
  return {
    {LEFT_KNEE, keisan::make_degree(left)}, {RIGHT_KNEE, keisan::make_degree(right)}};
}

struct Harness
{
  GaitLog log;
  WalkConfig config;
  std::unique_ptr<WalkEngine> engine;

  Harness() { engine = std::make_unique<WalkEngine>(config, std::make_unique<FakeGait>(log)); }

  EngineOutput tick(const EngineInput & input = EngineInput()) { return engine->tick(input); }

  // returns the output of the tick the step lands
  EngineOutput land_step()
  {
    log.next_step = StepTaken();
    return tick();
  }

  // joints reported at zero, then ticks until standing
  void stand_up()
  {
    EngineInput input;
    input.current_servos = knees(0.0, 0.0);
    tick(input);
    for (int i = 0; i < 200 && engine->state() != WalkState::Standing; ++i) {
      tick();
    }
    ASSERT_EQ(engine->state(), WalkState::Standing);
  }
};

EngineInput walk_request(double x_move)
{
  EngineInput input;
  WalkRequest request;
  request.is_running = true;
  request.x_move = x_move;
  input.request = request;
  return input;
}

EngineInput stop_request(double x_move = 0.0)
{
  EngineInput input = walk_request(x_move);
  input.request->is_running = false;
  return input;
}

EngineInput action_started()
{
  EngineInput input;
  input.is_action_running = true;
  return input;
}

EngineInput action_finished()
{
  EngineInput input;
  input.is_action_running = false;
  return input;
}

}  // namespace

TEST(WalkEngine, SendsNothingBeforeTheJointsAreReported)
{
  Harness harness;
  const EngineOutput output = harness.tick();
  EXPECT_FALSE(output.servos.has_value());
  EXPECT_EQ(output.state, WalkState::Settling);
}

TEST(WalkEngine, EasesFromTheCurrentJointsToTheStandInTheStandDuration)
{
  Harness harness;
  EngineInput input;
  // different distances must still arrive together
  input.current_servos = knees(0.0, 40.0);
  EngineOutput output = harness.tick(input);
  ASSERT_TRUE(output.servos.has_value());
  // the ease starts at rest, so the first tick barely moves
  EXPECT_NEAR(output.servos->at(LEFT_KNEE).degree(), 0.0, 0.02);
  EXPECT_NEAR(output.servos->at(RIGHT_KNEE).degree(), 40.0, 0.02);

  const int duration_ticks =
    static_cast<int>(std::round(harness.config.robot.stand_duration / hokou::CONTROL_PERIOD));
  std::vector<ServoAngles> outputs = {*output.servos};
  while (harness.engine->state() == WalkState::Settling && outputs.size() < 400) {
    outputs.push_back(*harness.tick().servos);
  }
  EXPECT_EQ(harness.engine->state(), WalkState::Standing);
  EXPECT_NEAR(static_cast<double>(outputs.size()), duration_ticks + 1, 1.0);

  // halfway through, both knees are halfway
  const ServoAngles & middle = outputs[duration_ticks / 2 - 1];
  EXPECT_NEAR(middle.at(LEFT_KNEE).degree(), -STAND_KNEE / 2.0, 0.5);
  EXPECT_NEAR(middle.at(RIGHT_KNEE).degree(), (40.0 + STAND_KNEE) / 2.0, 0.5);

  // fastest in the middle and slow at both ends
  double largest = 0.0;
  for (size_t i = 1; i < outputs.size(); ++i) {
    const auto change = outputs[i].at(LEFT_KNEE) - outputs[i - 1].at(LEFT_KNEE);
    largest = std::max(largest, std::fabs(change.degree()));
  }
  EXPECT_NEAR(largest, M_PI / 2.0 * STAND_KNEE / duration_ticks, 0.01);
  EXPECT_NEAR(outputs.back().at(LEFT_KNEE).degree(), -STAND_KNEE, 1e-9);
  EXPECT_NEAR(outputs.back().at(RIGHT_KNEE).degree(), STAND_KNEE, 1e-9);
}

TEST(WalkEngine, UnreportedJointStartsAtTheStand)
{
  Harness harness;
  EngineInput input;
  input.current_servos = ServoAngles{{LEFT_KNEE, keisan::make_degree(0.0)}};
  const EngineOutput output = harness.tick(input);

  ASSERT_TRUE(output.servos.has_value());
  EXPECT_NEAR(output.servos->at(LEFT_KNEE).degree(), 0.0, 0.02);
  EXPECT_NEAR(output.servos->at(RIGHT_KNEE).degree(), STAND_KNEE, 1e-9);
}

TEST(WalkEngine, JointSpeedStillCapsAShortStandDuration)
{
  Harness harness;
  harness.config.robot.stand_duration = 0.01;
  harness.engine = std::make_unique<WalkEngine>(
    harness.config, std::make_unique<FakeGait>(harness.log));
  EngineInput input;
  input.current_servos = knees(0.0, 0.0);
  EngineOutput output = harness.tick(input);

  const double max_step =
    keisan::make_radian(harness.config.robot.max_joint_velocity * hokou::CONTROL_PERIOD).degree();
  ASSERT_TRUE(output.servos.has_value());
  EXPECT_NEAR(output.servos->at(LEFT_KNEE).degree(), -max_step, 1e-9);

  int ticks = 1;
  while (harness.engine->state() == WalkState::Settling && ticks < 200) {
    output = harness.tick();
    ticks += 1;
  }
  EXPECT_EQ(harness.engine->state(), WalkState::Standing);
  EXPECT_NEAR(ticks, std::ceil(STAND_KNEE / max_step) + 1, 1.0);
}

TEST(WalkEngine, NeverSendsTheHead)
{
  Harness harness;
  harness.stand_up();
  const EngineOutput output = harness.tick();
  ASSERT_TRUE(output.servos.has_value());
  EXPECT_EQ(output.servos->count(NECK_YAW), 0u);
}

TEST(WalkEngine, WalkRequestDuringTheRampStartsOnceStanding)
{
  Harness harness;
  EngineInput input = walk_request(20.0);
  input.current_servos = knees(0.0, 0.0);
  harness.tick(input);
  EXPECT_EQ(harness.log.starts, 0);

  for (int i = 0; i < 200 && harness.log.starts == 0; ++i) {
    harness.tick();
  }
  EXPECT_EQ(harness.log.starts, 1);
  EXPECT_EQ(harness.engine->state(), WalkState::Walking);
  // the first step only grows by the allowed change
  EXPECT_NEAR(harness.log.started->forward, harness.config.command.max_forward_change, 1e-9);
}

TEST(WalkEngine, RunWithZeroCommandStepsInPlace)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(0.0));
  EXPECT_EQ(harness.engine->state(), WalkState::Walking);
  EXPECT_EQ(harness.log.starts, 1);
  EXPECT_TRUE(harness.log.started->is_zero());
}

TEST(WalkEngine, CommandGrowsOneChangePerLandedStep)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(30.0));
  harness.tick();
  EXPECT_TRUE(harness.log.requests.empty());

  harness.log.next_step = StepTaken();
  harness.tick();
  ASSERT_EQ(harness.log.requests.size(), 1u);
  EXPECT_NEAR(
    harness.log.requests[0].forward, 2.0 * harness.config.command.max_forward_change, 1e-9);
}

TEST(WalkEngine, StopSlowsDownOneChangePerStepBeforeClosingThePlan)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(30.0));
  harness.land_step();
  harness.land_step();
  ASSERT_EQ(harness.log.requests.size(), 2u);
  const double top_speed = harness.log.requests.back().forward;
  const double change = harness.config.command.max_forward_change;

  harness.tick(stop_request(30.0));
  EXPECT_EQ(harness.engine->state(), WalkState::Stopping);
  EXPECT_EQ(harness.log.stops, 0);

  int slower_steps = 0;
  for (int step = 0; step < 10 && harness.log.stops == 0; ++step) {
    harness.land_step();
    if (harness.log.stops == 0) {
      slower_steps += 1;
      EXPECT_NEAR(harness.log.requests.back().forward, top_speed - slower_steps * change, 1e-9);
    }
  }
  EXPECT_EQ(harness.log.stops, 1);
  EXPECT_EQ(slower_steps, static_cast<int>(std::ceil(top_speed / change - 1e-9)) - 1);

  // the closing steps have nothing left to slow down
  harness.land_step();
  harness.land_step();
  EXPECT_EQ(harness.log.stops, 1);

  harness.log.is_walking = false;
  harness.tick();
  EXPECT_EQ(harness.engine->state(), WalkState::Standing);
}

TEST(WalkEngine, StopWhileSteppingInPlaceClosesThePlanAtOnce)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(0.0));
  ASSERT_TRUE(harness.log.started->is_zero());

  harness.tick(stop_request());
  EXPECT_EQ(harness.engine->state(), WalkState::Stopping);
  EXPECT_EQ(harness.log.stops, 1);

  harness.land_step();
  harness.land_step();
  EXPECT_EQ(harness.log.stops, 1);
  EXPECT_TRUE(harness.log.requests.empty());
}

TEST(WalkEngine, WalkingAgainWhileStoppingSpeedsUpFromTheCurrentStep)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(30.0));
  harness.land_step();
  harness.land_step();
  const double top_speed = harness.log.requests.back().forward;

  harness.tick(stop_request(30.0));
  harness.land_step();
  harness.tick(walk_request(30.0));
  EXPECT_EQ(harness.engine->state(), WalkState::Walking);
  EXPECT_NEAR(harness.log.requests.back().forward, top_speed, 1e-9);
  EXPECT_EQ(harness.log.stops, 0);
}

TEST(WalkEngine, StatusReportsAmplitudesThatFallToZeroWhenStopping)
{
  Harness harness;
  harness.stand_up();
  EXPECT_FALSE(harness.tick().status.is_running);

  harness.tick(walk_request(20.0));
  EngineOutput output;
  for (int step = 0; step < 5; ++step) {
    output = harness.land_step();
  }
  EXPECT_TRUE(output.status.is_running);
  EXPECT_NEAR(output.status.amplitude.x, 20.0, 1e-6);

  harness.tick(stop_request());
  for (int step = 0; step < 5; ++step) {
    output = harness.land_step();
  }
  EXPECT_TRUE(output.status.is_running);
  EXPECT_NEAR(output.status.amplitude.x, 0.0, 1e-9);

  harness.log.is_walking = false;
  EXPECT_FALSE(harness.tick().status.is_running);
}

TEST(WalkEngine, DeltaPositionOnlyOnTheTickAStepLands)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(20.0));

  EngineInput facing_down;
  facing_down.imu_yaw = keisan::make_degree(90.0);
  EXPECT_NEAR(harness.tick(facing_down).delta_position.x, 0.0, 1e-12);

  harness.log.next_step = StepTaken();
  harness.log.next_step->forward = 0.05;
  const EngineOutput landed = harness.tick();
  // clockwise 90 degree faces field +y
  EXPECT_NEAR(landed.delta_position.x, 0.0, 1e-9);
  EXPECT_NEAR(landed.delta_position.y, 5.0, 1e-9);
  EXPECT_NEAR(landed.status.odometry.y, 5.0, 1e-9);
  EXPECT_FALSE(landed.is_imu_missing);
  EXPECT_NEAR(harness.tick().delta_position.y, 0.0, 1e-12);
}

TEST(WalkEngine, DeltaPositionIsZeroWhileStanding)
{
  Harness harness;
  harness.stand_up();
  for (int tick = 0; tick < 10; ++tick) {
    const EngineOutput output = harness.tick();
    EXPECT_EQ(output.delta_position.x, 0.0);
    EXPECT_EQ(output.delta_position.y, 0.0);
  }
}

TEST(WalkEngine, SetOdometryMovesThePosition)
{
  Harness harness;
  EngineInput input;
  input.requested_odometry = keisan::Point2(200.0, 300.0);
  const EngineOutput output = harness.tick(input);
  EXPECT_NEAR(output.status.odometry.x, 200.0, 1e-12);
  EXPECT_NEAR(output.status.odometry.y, 300.0, 1e-12);
}

TEST(WalkEngine, YawOlderThanHalfASecondCountsAsMissing)
{
  Harness harness;
  EngineInput input;
  input.imu_yaw = keisan::make_degree(0.0);
  EXPECT_FALSE(harness.tick(input).is_imu_missing);
  EngineOutput output;
  for (int tick = 0; tick < 64; ++tick) {
    output = harness.tick();
  }
  EXPECT_TRUE(output.is_imu_missing);
}

TEST(WalkEngine, PlannedTurnStartsFromTheLastImuYaw)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(20.0));

  EngineInput facing_down;
  facing_down.imu_yaw = keisan::make_degree(90.0);
  harness.tick(facing_down);
  harness.log.next_step = StepTaken();
  harness.tick();

  // the imu turns further between landings and then stops
  EngineInput turned_around;
  turned_around.imu_yaw = keisan::make_degree(180.0);
  harness.tick(turned_around);
  for (int tick = 0; tick < 64; ++tick) {
    harness.tick();
  }

  harness.log.next_step = StepTaken();
  harness.log.next_step->forward = 0.05;
  const EngineOutput landed = harness.tick();
  ASSERT_TRUE(landed.is_imu_missing);
  // clockwise 180 degree faces field -x
  EXPECT_NEAR(landed.delta_position.x, -5.0, 1e-9);
  EXPECT_NEAR(landed.delta_position.y, 0.0, 1e-9);
}

TEST(WalkEngine, ActionStopsTheJointsAndSettlesAgainFromTheCurrentPose)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(20.0));

  const EngineOutput suspended = harness.tick(action_started());
  EXPECT_EQ(suspended.state, WalkState::Suspended);
  EXPECT_FALSE(suspended.servos.has_value());
  EXPECT_EQ(harness.log.cancels, 1);

  // the action left the knees somewhere else
  EngineInput after_action = action_finished();
  after_action.current_servos = knees(-20.0, 20.0);
  const EngineOutput settling = harness.tick(after_action);
  EXPECT_EQ(settling.state, WalkState::Settling);
  ASSERT_TRUE(settling.servos.has_value());
  EXPECT_NEAR(settling.servos->at(RIGHT_KNEE).degree(), 20.0, 0.02);
  EXPECT_GT(settling.servos->at(RIGHT_KNEE).degree(), 20.0);

  // the earlier walk request resumes once standing again
  for (int i = 0; i < 200 && harness.log.starts < 2; ++i) {
    harness.tick();
  }
  EXPECT_EQ(harness.log.starts, 2);
}

TEST(WalkEngine, StandsAtOnceWhenTheActionEndsNearTheStand)
{
  Harness harness;
  harness.stand_up();
  harness.tick(action_started());

  EngineInput after_action = action_finished();
  after_action.current_servos = knees(-STAND_KNEE + 2.0, STAND_KNEE - 1.0);
  const EngineOutput settling = harness.tick(after_action);
  ASSERT_TRUE(settling.servos.has_value());
  EXPECT_NEAR(settling.servos->at(LEFT_KNEE).degree(), -STAND_KNEE, 1e-9);
  EXPECT_NEAR(settling.servos->at(RIGHT_KNEE).degree(), STAND_KNEE, 1e-9);
  EXPECT_FALSE(settling.slow_stand_gap.has_value());
  EXPECT_EQ(harness.tick().state, WalkState::Standing);
}

TEST(WalkEngine, ReportsTheFarthestJointOnceWhenTheActionEndsFarFromTheStand)
{
  Harness harness;
  harness.stand_up();
  harness.tick(action_started());

  EngineInput after_action = action_finished();
  after_action.current_servos = knees(-10.0, 20.0);
  const EngineOutput settling = harness.tick(after_action);
  ASSERT_TRUE(settling.slow_stand_gap.has_value());
  EXPECT_EQ(settling.slow_stand_gap->id, LEFT_KNEE);
  EXPECT_NEAR(settling.slow_stand_gap->angle.degree(), STAND_KNEE - 10.0, 1e-9);
  EXPECT_FALSE(harness.tick().slow_stand_gap.has_value());
}

TEST(WalkEngine, DoesNotReportAFarStandAtStart)
{
  Harness harness;
  EngineInput input;
  input.current_servos = knees(0.0, 0.0);
  EXPECT_FALSE(harness.tick(input).slow_stand_gap.has_value());
}

TEST(WalkEngine, ReportsClampedCommandsOnlyWhileRunning)
{
  Harness harness;
  harness.stand_up();
  EXPECT_TRUE(harness.tick(walk_request(500.0)).is_command_clamped);
  EXPECT_FALSE(harness.tick(stop_request(500.0)).is_command_clamped);
}

TEST(LimitSpeed, ClampsLargeChanges)
{
  const auto limited =
    hokou::limit_speed(servos({{1, 0.0}, {2, 10.0}}), servos({{1, 1.0}, {2, 20.0}}), MAX_STEP);
  EXPECT_DOUBLE_EQ(limited.at(1).degree(), 1.0);
  EXPECT_DOUBLE_EQ(limited.at(2).degree(), 12.0);
}

TEST(LimitSpeed, ReachesATargetExactlyOneStepAway)
{
  const auto limited = hokou::limit_speed(servos({{1, 10.0}}), servos({{1, 12.0}}), MAX_STEP);
  EXPECT_DOUBLE_EQ(limited.at(1).degree(), 12.0);
}

TEST(LimitSpeed, ClampsLargeDecreases)
{
  const auto limited = hokou::limit_speed(servos({{1, 10.0}}), servos({{1, -30.0}}), MAX_STEP);
  EXPECT_DOUBLE_EQ(limited.at(1).degree(), 8.0);
}

TEST(LimitSpeed, PassesIdsWithoutHistory)
{
  const auto limited = hokou::limit_speed(servos({}), servos({{3, 45.0}}), MAX_STEP);
  EXPECT_DOUBLE_EQ(limited.at(3).degree(), 45.0);
}

TEST(WalkEngine, HoldsTheLastServosWhenTheGaitFails)
{
  Harness harness;
  harness.stand_up();
  const auto held = harness.tick().servos;

  harness.log.failing_poses = 1;
  const EngineOutput output = harness.tick();
  ASSERT_TRUE(output.failure.has_value());
  EXPECT_EQ(*output.failure, "qp failed");
  EXPECT_EQ(output.servos, held);
  EXPECT_EQ(output.state, WalkState::Standing);
}

TEST(WalkEngine, SendsNothingWhenTheGaitFailsBeforeTheJointsAreReported)
{
  Harness harness;
  harness.log.failing_poses = 1;
  const EngineOutput output = harness.tick();
  EXPECT_TRUE(output.failure.has_value());
  EXPECT_FALSE(output.servos.has_value());
}

TEST(WalkEngine, StandsAgainTheTickAfterAFailureWhileWalking)
{
  Harness harness;
  harness.stand_up();
  harness.tick(walk_request(10.0));
  ASSERT_EQ(harness.engine->state(), WalkState::Walking);

  harness.log.failing_poses = 1;
  EXPECT_EQ(harness.tick().state, WalkState::Walking);
  EXPECT_EQ(harness.tick().state, WalkState::Settling);
  EXPECT_EQ(harness.log.cancels, 1);
}

TEST(WalkEngine, AFailureWhileStandingDoesNotStopTheNextWalk)
{
  Harness harness;
  harness.stand_up();
  harness.log.failing_poses = 1;
  harness.tick();

  EXPECT_EQ(harness.tick(walk_request(10.0)).state, WalkState::Walking);
  EXPECT_EQ(harness.tick().state, WalkState::Walking);
  EXPECT_EQ(harness.log.cancels, 0);
}

TEST(WalkEngine, StandsAgainWhenTheWalkCannotStart)
{
  Harness harness;
  harness.stand_up();
  const auto held = harness.tick().servos;

  harness.log.is_start_failing = true;
  const EngineOutput output = harness.tick(walk_request(10.0));
  ASSERT_TRUE(output.failure.has_value());
  EXPECT_EQ(*output.failure, "plan failed");
  EXPECT_EQ(output.servos, held);
  EXPECT_EQ(harness.tick().state, WalkState::Settling);
}

TEST(WalkEngine, ThrowsWhenTheGaitFailsThreeTimesWithinASecond)
{
  Harness harness;
  harness.stand_up();
  harness.log.failing_poses = 3;
  harness.tick();
  harness.tick();
  EXPECT_THROW(harness.tick(), std::runtime_error);
}

TEST(WalkEngine, KeepsRunningWhenFailuresAreASecondApart)
{
  Harness harness;
  harness.stand_up();
  for (int failure = 0; failure < 3; ++failure) {
    harness.log.failing_poses = 1;
    EXPECT_NO_THROW(harness.tick());
    for (int i = 0; i < 125; ++i) {
      harness.tick();
    }
  }
}

TEST(WalkEngine, ReportsAFailedReplanOnce)
{
  Harness harness;
  harness.stand_up();
  harness.log.is_replan_failed = true;
  EXPECT_TRUE(harness.tick().is_replan_failed);
  EXPECT_FALSE(harness.tick().is_replan_failed);
}
