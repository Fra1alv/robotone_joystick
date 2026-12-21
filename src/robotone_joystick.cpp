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
 * @note clean code and optimized
 * @brief This file implements the node robotone_joystick_node. It reads the
 * buttons and axes of one gamepad, opens the device again after it was
 * unplugged, and publishes the state as sensor_msgs/msg/Joy.
 *
 */
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>

#include "robotone_joystick/robotone_joystick.hpp"

using robotone::teleop::RobotoneJoystick;

namespace
{
constexpr int kLogPeriodMs = 5000;  // The same warning at most this often
}  // namespace

/**
 * @brief Construct a new Robotone Joystick and define the parameters
 */
RobotoneJoystick::RobotoneJoystick(const std::string & name)
: rclcpp::Node(name)
{
  RCLCPP_INFO(this->get_logger(), "Initiating RobotOne - RobotOne Joystick Node ...");

  // Settings, normally from config/xbox_config.yaml. The defaults are the values of that file.
  // dev has none: a guessed device (js0) can be something that is no gamepad at all.
  config_.topic_name = this->declare_parameter<std::string>("topic_name", "/robotone_joystick");
  config_.dev = this->declare_parameter<std::string>("dev", "");
  config_.debug = this->declare_parameter<bool>("debug", false);
  config_.autorepeat_rate = this->declare_parameter<int>("autorepeat_rate", 10);
  config_.coalesce_interval = this->declare_parameter<int>("coalesce_interval", 1);
  config_.deadzone = this->declare_parameter<double>("deadzone", 0.05);

  // A wrong setting stops the node here, with its name, instead of doing harm later
  if (config_.dev.empty()) {
    throw std::invalid_argument(
            "Setting 'dev' is missing: give the gamepad's device, "
            "e.g. /dev/input/by-id/usb-...-joystick (see config/xbox_config.yaml)");
  }
  if (config_.topic_name.empty()) {
    throw std::invalid_argument("Setting 'topic_name' is empty");
  }
  if (config_.autorepeat_rate < 0) {
    throw std::invalid_argument("Setting 'autorepeat_rate' must be 0 (off) or more, in Hz");
  }
  if (config_.coalesce_interval < 1) {
    throw std::invalid_argument("Setting 'coalesce_interval' must be 1 or more, in ms");
  }
  if (!(config_.deadzone >= 0.0 && config_.deadzone < 1.0)) {
    throw std::invalid_argument("Setting 'deadzone' must be 0 or more and less than 1");
  }

  if (config_.debug) {
    RCLCPP_INFO(this->get_logger(), "Debug mode is enabled.");
    RCLCPP_INFO(this->get_logger(), "Topic name: %s", config_.topic_name.c_str());
    RCLCPP_INFO(this->get_logger(), "Device path: %s", config_.dev.c_str());
    RCLCPP_INFO(this->get_logger(), "Autorepeat rate: %d", config_.autorepeat_rate);
    RCLCPP_INFO(this->get_logger(), "Coalesce interval: %d", config_.coalesce_interval);
    RCLCPP_INFO(this->get_logger(), "Deadzone: %f", config_.deadzone);
  }

  last_pub_ = this->now();

  // Initializes a timer to periodically call the JoystickUpdate() method.
  update_timer_ = create_wall_timer(
      std::chrono::milliseconds(config_.coalesce_interval),
      std::bind(&RobotoneJoystick::JoystickUpdate, this));

    // Setup the joystick publisher
  joy_publisher_ =
    this->create_publisher<sensor_msgs::msg::Joy>(config_.topic_name, 10);
}

/**
 * @brief Close the device when the node ends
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
    return;  // Already connected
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

  // Retrieve axis/button counts. The kernel writes one byte each, so not straight into an int.
  __u8 num_axes = 0;
  __u8 num_buttons = 0;
  if (ioctl(joystick.file, JSIOCGAXES, &num_axes) == -1 ||
    ioctl(joystick.file, JSIOCGBUTTONS, &num_buttons) == -1)
  {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), kLogPeriodMs,
      "Failed to get the number of axes/buttons.");
    close(joystick.file);
    joystick.file = -1;
    return;
  }

  // Never more than the arrays hold
  joystick.num_axes = std::min<int>(num_axes, Joystick::kMaxAxes);
  joystick.num_buttons = std::min<int>(num_buttons, Joystick::kMaxButtons);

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
  joystick.file = -1;
  // Reset the connection status flag
  joystick.is_connected = false;

  // Forget the old state: nothing of it may show up after the next connection
  joystick.has_axis_event = false;
  joystick.has_buttons_event = false;
  joystick.num_axes = 0;
  joystick.num_buttons = 0;
  std::memset(joystick.button_state, 0, sizeof(joystick.button_state));
  std::memset(joystick.axes, 0, sizeof(joystick.axes));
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

    if (bytes == static_cast<ssize_t>(sizeof(joystick.event))) {
      if (joystick.event.type & JS_EVENT_BUTTON) {
        if (joystick.event.number >= joystick.num_buttons) {
          continue;  // A button the arrays have no room for
        }
        joystick.button_state[joystick.event.number] = joystick.event.value;
        joystick.has_buttons_event = true;
      } else if (joystick.event.type & JS_EVENT_AXIS) {
        if (joystick.event.number >= joystick.num_axes) {
          continue;  // An axis the arrays have no room for
        }
        joystick.axes[joystick.event.number] = ScaleAxis(joystick.event.value, config_.deadzone);
        joystick.has_axis_event = true;
      }
      continue;
    }

    if (bytes == -1 && errno == EAGAIN) {
      break;  // No more data to read right now (expected in non-blocking mode)
    }
    if (bytes == -1 && errno == EINTR) {
      continue;  // Interrupted by a signal: try again
    }

    // Unplugged (ENODEV) or broken in another way. Either way the state cannot be trusted any
    // more: close, so that nothing old is repeated, and let the timer open the device again.
    if (bytes == -1 && errno != ENODEV) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), kLogPeriodMs,
        "Error reading joystick input: %s", std::strerror(errno));
    } else if (bytes != -1) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), kLogPeriodMs,
        "Joystick gave %zd bytes instead of a whole event", bytes);
    }
    CloseJoystick(joystick);
    break;
  }
}

/**
 * @brief Timer callback: open the device if needed, read the events, publish
 */
void RobotoneJoystick::JoystickUpdate()
{
  bool should_publish = false;

  // We keep trying to connect until node shutdown or have a joystick connected.
  if (!joystick_.is_connected) {
    OpenJoystick(joystick_, config_.dev);

    if (!joystick_.is_connected) {
      // The timer runs every coalesce_interval (1 ms): one message every few seconds is enough
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), kLogPeriodMs,
        "Waiting for joystick connection at: %s", config_.dev.c_str());
      return;
    }
  }

  ReadJoystickInput(joystick_);

  rclcpp::Time now = this->now();

  // Determine if we need to publish based on new events or autorepeat
  if (joystick_.has_buttons_event || joystick_.has_axis_event) {
    should_publish = true;
  } else if (config_.autorepeat_rate > 0) {
    auto duration_ms = (now - last_pub_).nanoseconds() / 1000000;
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
      robotone_joy_msg_.axes[i] = joystick_.axes[i];
    }

    robotone_joy_msg_.header.stamp = now;
    robotone_joy_msg_.header.frame_id = "joy";  // As the ROS joy driver names it

    joy_publisher_->publish(robotone_joy_msg_);
    last_pub_ = now;

    if (config_.debug && joystick_.has_buttons_event) {
      RCLCPP_INFO(this->get_logger(), "Published Joy Msg");
    }
  }
}
