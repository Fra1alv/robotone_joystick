/**
 * Copyright (C) 2025 A. Freire
 *
 * This file is part of RobotOne
 *
 * RobotOne is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * RobotOne is distributed in the hope that it will be useful
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with RobotOne.  If not, see <http://www.gnu.org/licenses/>.
 *
 * @file robotone_joystick_node.cpp
 * @version 0.1.1
 * @date 2026-06-28
 * @brief Joystick node for RobotOne project
 *
 */
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "robotone_joystick/robotone_joystick.hpp"

int main(int argc, char * argv[])
{
  // Initialization
  rclcpp::init(argc, argv);

  // A wrong or missing setting ends the node here with one clear line, not with a crash
  try {
    // Set executor
    std::shared_ptr<rclcpp::Executor> executor =
      std::make_shared<rclcpp::executors::SingleThreadedExecutor>();

    // Create Joystick node
    auto joystick_node =
      std::make_shared<robotone::teleop::RobotoneJoystick>("robotone_joystick_node");

    // Run node
    executor->add_node(joystick_node);
    executor->spin();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("robotone_joystick_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
