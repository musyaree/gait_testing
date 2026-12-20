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

#ifndef HOKOU__NODE__WALK_NODE_HPP_
#define HOKOU__NODE__WALK_NODE_HPP_

#include <memory>

#include "aruku_interfaces/msg/point2.hpp"
#include "aruku_interfaces/msg/set_walking.hpp"
#include "aruku_interfaces/msg/status.hpp"
#include "competition_interfaces/msg/app_status.hpp"
#include "hokou/process/walk_engine.hpp"
#include "kansei_interfaces/msg/status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tachimawari_interfaces/msg/current_joints.hpp"
#include "tachimawari_interfaces/msg/set_joints.hpp"

namespace hokou
{

// no walking logic here, only messages in and out
class WalkNode
{
public:
  using AppStatus = competition_interfaces::msg::AppStatus;
  using CurrentJoints = tachimawari_interfaces::msg::CurrentJoints;
  using MeasurementStatus = kansei_interfaces::msg::Status;
  using PointMessage = aruku_interfaces::msg::Point2;
  using SetJoints = tachimawari_interfaces::msg::SetJoints;
  using SetWalking = aruku_interfaces::msg::SetWalking;
  using StatusMessage = aruku_interfaces::msg::Status;

  WalkNode(rclcpp::Node::SharedPtr node, std::unique_ptr<WalkEngine> engine);

private:
  void on_set_walking(const SetWalking::SharedPtr message);
  void on_app_status(const AppStatus::SharedPtr message);
  void on_current_joints(const CurrentJoints::SharedPtr message);
  void on_measurement_status(const MeasurementStatus::SharedPtr message);
  void on_set_odometry(const PointMessage::SharedPtr message);
  void on_tick();
  void publish_joints(const ServoAngles & servos);
  void publish_status(const WalkStatus & status);
  void publish_delta_position(const keisan::Point2 & delta_position);

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<WalkEngine> engine;
  // callbacks and the timer share one thread, so no lock is needed
  EngineInput next_input;
  WalkState last_state = WalkState::Settling;

  rclcpp::Subscription<SetWalking>::SharedPtr set_walking_subscriber;
  rclcpp::Subscription<AppStatus>::SharedPtr app_status_subscriber;
  rclcpp::Subscription<CurrentJoints>::SharedPtr current_joints_subscriber;
  rclcpp::Subscription<MeasurementStatus>::SharedPtr measurement_status_subscriber;
  rclcpp::Subscription<PointMessage>::SharedPtr set_odometry_subscriber;
  rclcpp::Publisher<SetJoints>::SharedPtr set_joints_publisher;
  rclcpp::Publisher<StatusMessage>::SharedPtr status_publisher;
  rclcpp::Publisher<PointMessage>::SharedPtr delta_position_publisher;
  rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace hokou

#endif  // HOKOU__NODE__WALK_NODE_HPP_
