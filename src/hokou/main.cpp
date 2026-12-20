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

#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "hokou/config/walk_config.hpp"
#include "hokou/gait/gait_planner.hpp"
#include "hokou/node/walk_node.hpp"
#include "hokou/process/walk_engine.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  if (arguments.size() < 2) {
    std::cerr << "usage: ros2 run hokou main <config folder>\n";
    return 1;
  }

  std::string config_folder = arguments[1];
  if (config_folder.back() != '/') {
    config_folder += '/';
  }

  const hokou::ConfigResult loaded = hokou::load_config_folder(config_folder);
  if (!loaded.is_valid()) {
    for (const auto & error : loaded.errors) {
      std::cerr << "config " << config_folder << ": " << error << "\n";
    }
    return 1;
  }

  auto node = std::make_shared<rclcpp::Node>("hokou");
  try {
    const std::string robot_model_directory =
      ament_index_cpp::get_package_share_directory("robot_model");
    auto gait = std::make_unique<hokou::GaitPlanner>(loaded.config, robot_model_directory);
    auto engine = std::make_unique<hokou::WalkEngine>(loaded.config, std::move(gait));
    hokou::WalkNode walk_node(node, std::move(engine));

    RCLCPP_INFO(node->get_logger(), "stand pose ready, config %s", config_folder.c_str());
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(node->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
