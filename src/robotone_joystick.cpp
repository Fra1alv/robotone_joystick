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
 * @file robotone_joystick.cpp
 * @version 0.1.1
 * @date 2026-06-28
 * @note clean code and optmized
 * @brief This file implements a node robotone_joystick_node to handle
 * joystick inputs for the Robotone project. It reads joystick
 * events->button_state and axes, manages device connections, and publishes the
 * data using ROS2 messages. Additionally, it handles feedback from the system
 * to c control joystick haptic responses.
 *
 */
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstring>
#include <rclcpp/utilities.hpp>

#include "robotone_joystick/robotone_joystick.hpp"

using namespace robotone::teleop;

/**
 * @brief Construct a new Robotone Joystick and define the parameters
 */
RobotoneJoystick::RobotoneJoystick(const std::string & name)
: rclcpp::Node(name, rclcpp::NodeOptions().use_intra_process_comms(true))
{
  RCLCPP_INFO(this->get_logger(), "Initiating RobotOne - RobotOne Joystick Node ...");

  // declare_parameter<T> does three things at once:
  // 1. Declares the parameter and locks it to type T.
  // 2. Sets a default value if the user didn't provide one.
  // 3. Returns the value (either user-provided or default) immediately.

  try {
    config_.topic_name = this->declare_parameter<std::string>("topic_name", "robotone_joy");
    config_.dev = this->declare_parameter<std::string>("dev", "/dev/input/js0");
    config_.debug = this->declare_parameter<bool>("debug", false);
    config_.autorepeat_rate = this->declare_parameter<int>("autorepeat_rate", 20);
    config_.coalesce_interval = this->declare_parameter<int>("coalesce_interval", 100);
    config_.deadzone = this->declare_parameter<double>("deadzone", 0.05);
  } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException & e) {
    RCLCPP_ERROR(this->get_logger(), "Parameter declaration failed: %s", e.what());
    throw;  // Re-throw the exception to indicate failure in parameter declaration
  }

  if (config_.debug) {
    RCLCPP_INFO(this->get_logger(), "Debug mode is enabled.");
    RCLCPP_INFO(this->get_logger(), "Topic name: %s", config_.topic_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Device path: %s", config_.dev.c_str());
    RCLCPP_INFO(this->get_logger(), "Autorepeat rate: %d", config_.autorepeat_rate);
    RCLCPP_INFO(this->get_logger(), "Coalesce interval: %d", config_.coalesce_interval);
    RCLCPP_INFO(this->get_logger(), "Deadzone: %f", config_.deadzone);
  }

  deadzone_scale_ = (config_.deadzone * 32767.0);
  scale_ = static_cast<float>(-1.0 / (1.0 - config_.deadzone) / 32767.0);


  // Initializes a timer to periodically call the JoystickUpdate() method.
  update_timer_ = create_wall_timer(
      std::chrono::milliseconds(config_.coalesce_interval),
      std::bind(&RobotoneJoystick::JoystickUpdate, this));

    // Setup the joystick publisher
  joy_publisher_ =
    this->create_publisher<sensor_msgs::msg::Joy>(config_.topic_name, 10);
}

/**
 * @brief Destroy the Robotone Joystick:: Robotone Joystick object
 *
 */
RobotoneJoystick::~RobotoneJoystick()
{
  // Close the joystick
  if (joystick_.is_connected) {
    CloseJoystick(joystick_);
  }
  RCLCPP_INFO(this->get_logger(), "Node %s shutdown", this->get_name());
}

/**
 * @brief Opens the joystick device and initializes its properties.
 *
 */
void RobotoneJoystick::OpenJoystick(Joystick & joystick, const std::string & joyPath)
{
  if (joystick.is_connected) {
    return; // Already connected
  }

  // Directly attempt to open the specific device path in non-blocking mode
  joystick.file = open(joyPath.c_str(), O_RDONLY | O_NONBLOCK);
  if (joystick.file == -1) {
    // Silently fail here, as the update loop handles logging the retry attempts
    return;
  }

  // Retrieve joystick name
  if (ioctl(joystick.file, JSIOCGNAME(sizeof(joystick.name)), joystick.name) < 0) {
    strncpy(joystick.name, "Unknown", sizeof(joystick.name));
  }

  // Retrieve axis/button counts
  if (ioctl(joystick.file, JSIOCGAXES, &joystick.num_axes) == -1 ||
    ioctl(joystick.file, JSIOCGBUTTONS, &joystick.num_buttons) == -1)
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to get the number of axes/buttons.");
    close(joystick.file);
    return;
  }

  // Pre-allocate the vectors to the correct size
  robotone_joy_msg_.axes.assign(joystick.num_axes, 0.0);
  robotone_joy_msg_.buttons.assign(joystick.num_buttons, 0);

  joystick.is_connected = true;
  RCLCPP_INFO(this->get_logger(), "Found joystick: %s (%s).", joystick.name, joyPath.c_str());
}

/**
 * @brief Close the file descriptor associated with the joystick device
 */
void RobotoneJoystick::CloseJoystick(Joystick & joystick)
{
  // Close the file descriptor associated with the joystick device
  close(joystick.file);
  // Reset the connection status flag
  joystick.is_connected = false;
}

/**
 * @brief Reads input from the joystick file descriptor and processes joystick
 * events.
 *
 */
void RobotoneJoystick::ReadJoystickInput(Joystick & joystick)
{
  joystick.has_axis_event = false;
  joystick.has_buttons_event = false;

  // Read all available events in the buffer (handles multiple events per tick)
  while (true) {
    ssize_t bytes = read(joystick.file, &joystick.event, sizeof(joystick.event));

    if (bytes == -1) {
      if (errno == EAGAIN) {
        break; // No more data to read right now (expected in non-blocking mode)
      } else if (errno == ENODEV) {
        // Device was unplugged
        CloseJoystick(joystick);
        break;
      } else {
        RCLCPP_ERROR(this->get_logger(), "Error reading joystick input: %s", std::strerror(errno));
        break;
      }
    }

    if (bytes == sizeof(joystick.event)) {
      if (joystick.event.type & JS_EVENT_INIT) {
        joystick.is_initialized = true; // NOTE: This flag is set when the joystick is initialized,
        // but it doesn't necessarily mean that the joystick is fully ready for use.
        //Additional checks may be needed to confirm readiness.
      }

      if (joystick.event.type & JS_EVENT_BUTTON) {
        joystick.button_state[joystick.event.number] = joystick.event.value;
        joystick.has_buttons_event = true;

      } else if (joystick.event.type & JS_EVENT_AXIS) {
        // Apply deadzone and scaling calculation safely
        double axis_value = static_cast<double>(joystick.event.value);
        if (axis_value > deadzone_scale_) {
          axis_value -= deadzone_scale_;
        } else if (axis_value < -deadzone_scale_) {
          axis_value += deadzone_scale_;
        } else {
          axis_value = 0.0;
        }

        joystick.axes[joystick.event.number].value = static_cast<float>(axis_value * scale_);
        // Invert axis if needed (often necessary for standard ROS coordinate frames)
        if (joystick.event.number == 1 || joystick.event.number == 3) {
          joystick.axes[joystick.event.number].value *= -1.0;
        }

        joystick.has_axis_event = true;
      }
    }
  }
}

/**
 * @brief Continuously monitors joystick events using inotify and processes
 * them.
 *
 * @note it should handle any necessary processing or resource management related to
 * the joystick events.
 */
void RobotoneJoystick::JoystickUpdate()
{
  static rclcpp::Time last_pub = this->now();
  joystick_.is_initialized = false;
  static int connection_attempts = 0;
  bool should_publish = false;


    // We keep trying to connect until node shutdown or have a joystick connected.
  if (!joystick_.is_connected) {
    OpenJoystick(joystick_, config_.dev);

    if (!joystick_.is_connected) {
      // Throttle the error message so it doesn't flood the terminal every 100ms
      if (connection_attempts % 10 == 0) {
        RCLCPP_WARN(this->get_logger(), "Waiting for joystick connection at: %s",
          config_.dev.c_str());
      }
      connection_attempts++;
      return;
    } else {
      connection_attempts = 0;
    }

  }

  ReadJoystickInput(joystick_);

  rclcpp::Time now = this->now();

  // Determine if we need to publish based on new events or autorepeat
  if (joystick_.has_buttons_event || joystick_.has_axis_event) {
    should_publish = true;
  } else if (config_.autorepeat_rate > 0) {
    auto duration_ms = (now - last_pub).nanoseconds() / 1000000;
    if (duration_ms >= (1000.0 / config_.autorepeat_rate)) {
      should_publish = true;
    }
  }

  // Build and publish the message
  if (should_publish && joystick_.is_connected) {
    for (size_t i = 0; i < robotone_joy_msg_.buttons.size(); ++i) {
      robotone_joy_msg_.buttons[i] = joystick_.button_state[i] ? 1 : 0;
    }
    for (size_t i = 0; i < robotone_joy_msg_.axes.size(); ++i) {
      robotone_joy_msg_.axes[i] = joystick_.axes[i].value;
    }

    robotone_joy_msg_.header.stamp = now;
    robotone_joy_msg_.header.frame_id = "joy"; // Standard ROS convention is usually "joy"

    joy_publisher_->publish(robotone_joy_msg_);
    last_pub = now;

    if (config_.debug && joystick_.has_buttons_event) {
      RCLCPP_INFO(this->get_logger(), "Published Joy Msg");
    }

  }
}
