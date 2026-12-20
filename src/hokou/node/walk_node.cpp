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

#include "hokou/node/walk_node.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <utility>

#include "tachimawari/joint/model/joint_id.hpp"
#include "tachimawari/joint/utils/middleware.hpp"

namespace hokou
{

namespace
{

constexpr auto TICK = std::chrono::microseconds(static_cast<int>(CONTROL_PERIOD * 1e6));
constexpr int WARN_PERIOD_MS = 3000;

const char * state_name(WalkState state)
{
  switch (state) {
    case WalkState::Settling:
      return "settling";
    case WalkState::Standing:
      return "standing";
    case WalkState::Walking:
      return "walking";
    case WalkState::Stopping:
      return "stopping";
    case WalkState::Suspended:
      return "suspended";
  }
  return "unknown";
}

}  // namespace

WalkNode::WalkNode(rclcpp::Node::SharedPtr node, std::unique_ptr<WalkEngine> engine)
: node(node), engine(std::move(engine))
{
  // subscriber
  set_walking_subscriber = node->create_subscription<SetWalking>(
    "walking/set_walking", 10,
    [this](const SetWalking::SharedPtr message) { on_set_walking(message); });
  app_status_subscriber = node->create_subscription<AppStatus>(
    "competition/app_status", 10,
    [this](const AppStatus::SharedPtr message) { on_app_status(message); });
  current_joints_subscriber = node->create_subscription<CurrentJoints>(
    "joint/current_joints", 10,
    [this](const CurrentJoints::SharedPtr message) { on_current_joints(message); });
  measurement_status_subscriber = node->create_subscription<MeasurementStatus>(
    "measurement/status", 10,
    [this](const MeasurementStatus::SharedPtr message) { on_measurement_status(message); });
  set_odometry_subscriber = node->create_subscription<PointMessage>(
    "walking/set_odometry", 10,
    [this](const PointMessage::SharedPtr message) { on_set_odometry(message); });

  // publisher
  set_joints_publisher = node->create_publisher<SetJoints>("joint/set_joints", 10);
  status_publisher = node->create_publisher<StatusMessage>("walking/status", 10);
  delta_position_publisher = node->create_publisher<PointMessage>("walking/delta_position", 10);

  // follows simulation time when use_sim_time is set
  timer = node->create_timer(TICK, [this]() { on_tick(); });
}

void WalkNode::on_set_walking(const SetWalking::SharedPtr message)
{
  WalkRequest request;
  request.is_running = message->run;
  request.x_move = message->x_move;
  request.y_move = message->y_move;
  request.a_move = message->a_move;
  request.aim_on = message->aim_on;
  next_input.request = request;
}

void WalkNode::on_app_status(const AppStatus::SharedPtr message)
{
  next_input.is_action_running = message->action_manager_status;
}

void WalkNode::on_current_joints(const CurrentJoints::SharedPtr message)
{
  ServoAngles servos;
  for (const auto & joint : message->joints) {
    servos[joint.id] = keisan::make_degree(static_cast<double>(joint.position));
  }
  next_input.current_servos = servos;
}

void WalkNode::on_measurement_status(const MeasurementStatus::SharedPtr message)
{
  if (!message->is_calibrated) return;
  next_input.imu_yaw = keisan::make_degree(message->orientation.yaw);
}

void WalkNode::on_set_odometry(const PointMessage::SharedPtr message)
{
  next_input.requested_odometry = keisan::Point2(message->x, message->y);
}

void WalkNode::on_tick()
{
  const EngineOutput output = engine->tick(next_input);
  next_input = EngineInput(); // clear for the next tick

  if (output.state != last_state) {
    RCLCPP_INFO(
      node->get_logger(), "%s -> %s", state_name(last_state), state_name(output.state));
    last_state = output.state;
  }

  if (output.is_command_clamped) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), WARN_PERIOD_MS,
      "set_walking is beyond limits in walking.json and was clamped");
  }

  if (output.is_imu_missing && output.status.is_running) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), WARN_PERIOD_MS,
      "no calibrated imu yaw, odometry turns with the planned steps");
  }

  if (output.failure.has_value()) {
    RCLCPP_ERROR(
      node->get_logger(), "the gait failed, the joints are held for this tick: %s",
      output.failure->c_str());
  }

  if (output.is_replan_failed) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), WARN_PERIOD_MS,
      "replanning failed, the robot keeps the previous steps");
  }

  if (output.slow_stand_gap.has_value()) {
    RCLCPP_WARN(
      node->get_logger(), "action ended off the stand pose: %s is %.1f degree away, "
      "match the walk_ready action to the current stand pose",
      tachimawari::joint::JointId::by_id.at(output.slow_stand_gap->id).c_str(),
      output.slow_stand_gap->angle.degree());
  }

  publish_status(output.status);
  publish_delta_position(output.delta_position);

  if (output.servos.has_value()) {
    publish_joints(*output.servos);
  } else if (output.state == WalkState::Settling && !output.failure.has_value()) {
    RCLCPP_WARN_THROTTLE(
      node->get_logger(), *node->get_clock(), WARN_PERIOD_MS,
      "waiting for joint/current_joints before moving to the stand pose");
  }
}

void WalkNode::publish_joints(const ServoAngles & servos)
{
  SetJoints message;
  message.control_type = tachimawari::joint::Middleware::FOR_WALKING;
  for (const auto & [id, angle] : servos) {
    tachimawari_interfaces::msg::Joint joint;
    joint.id = id;
    joint.position = angle.degree();
    message.joints.push_back(joint);
  }
  set_joints_publisher->publish(message);
}

void WalkNode::publish_status(const WalkStatus & status)
{
  StatusMessage message;
  message.is_running = status.is_running;
  message.x_amplitude = status.amplitude.x;
  message.y_amplitude = status.amplitude.y;
  message.a_amplitude = status.amplitude.a;
  message.odometry.x = status.odometry.x;
  message.odometry.y = status.odometry.y;
  status_publisher->publish(message);
}

// sent every tick, zero except on the tick a step lands
void WalkNode::publish_delta_position(const keisan::Point2 & delta_position)
{
  PointMessage message;
  message.x = delta_position.x;
  message.y = delta_position.y;
  delta_position_publisher->publish(message);
}

}  // namespace hokou
