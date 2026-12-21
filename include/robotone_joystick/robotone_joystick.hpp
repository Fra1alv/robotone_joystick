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
 * @file robotone_joystick.hpp
 * @version 0.1.1
 * @date 2026-06-28
 * @note clean code and optimized
 * @brief This header file defines the ROS 2 node RobotoneJoystick. It opens one
 * gamepad through the Linux joystick interface, reads its buttons and axes and
 * publishes them as sensor_msgs/msg/Joy. It sends no drive commands: that is the
 * job of robotone_teleop.
 *
 */
#ifndef ROBOTONE_JOYSTICK__ROBOTONE_JOYSTICK_HPP_
#define ROBOTONE_JOYSTICK__ROBOTONE_JOYSTICK_HPP_

#include <linux/joystick.h>

#include <algorithm>
#include <cstring>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>

/**
 * @defgroup joystick_methods Joystick Methods
 * @brief Group for joystick-related methods
 *
 */
namespace robotone
{
namespace teleop
{
/**
 * @brief Turn a raw axis value of the device into the value that is published.
 *
 * Values inside the deadzone give 0. The rest is stretched so that the full
 * travel still reaches 1, and the sign is turned as the ROS joy driver does
 * (stick forward or left is positive). The result never leaves -1..1.
 *
 * @param raw Value from the device, -32767 to 32767.
 * @param deadzone Part of the travel around the centre that counts as 0; 0 up to, not including, 1.
 * @return The axis value, -1 to 1.
 */
inline double ScaleAxis(int raw, double deadzone)
{
  const double kRawMax = 32767.0;
  const double dead = deadzone * kRawMax;
  double value = static_cast<double>(raw);

  if (value > dead) {
    value -= dead;
  } else if (value < -dead) {
    value += dead;
  } else {
    return 0.0;
  }

  return std::clamp(-value / ((1.0 - deadzone) * kRawMax), -1.0, 1.0);
}

/**
 * @brief Reads one gamepad and publishes its state.
 *
 * A timer runs every coalesce_interval milliseconds. It opens the device when it
 * is not open yet, reads all waiting events and publishes one message when
 * something changed. With nothing new it repeats the last state autorepeat_rate
 * times a second, so that listeners can tell the gamepad is alive. When the
 * device is gone the node publishes nothing and keeps trying to open it again.
 */
class RobotoneJoystick : public rclcpp::Node
{
public:
  /**
   * @brief Construct a new Robotone Joystick object
   *
   * @param name Name of ROS2 Node
   * @throws std::invalid_argument when a setting is missing or makes no sense.
   */
  explicit RobotoneJoystick(const std::string & name);

  /**
   * @brief Destroy the Robotone Joystick object
   *
   * @param none
   *
   */
  ~RobotoneJoystick();

public:
  /**
   * @brief Struct to represent the state of the joystick, including buttons and
   * axes.
   *
   */
  struct Joystick
  {
    static constexpr int kMaxAxes = 32;     ///< Maximum number of axis supported.
    static constexpr int kMaxButtons = 32;  ///< Maximum number of buttons supported.

    bool has_axis_event;             ///< Flag to indicate if an axis event ocurred.
    bool has_buttons_event;          ///< Flag to indicate if a button event ocurred.
    bool is_connected;               ///< Flag to indicate if joystick is connected.
    bool button_state[kMaxButtons];  ///< Array to store button states.
    double axes[kMaxAxes];           ///< Current value of each axis, -1 to 1.
    char name[128];                  ///< Name of the joystick device.
    int file;                        ///< File descriptor for the joystick device.
    int num_axes;                    ///< Number of axes detected.
    int num_buttons;                 ///< Number of buttons detected.
    struct js_event event;  ///< Struct to store the latest joystick event.

    /**
     * @brief Construct a new Joystick object
     *
     */
    Joystick()
    : has_axis_event(false),
      has_buttons_event(false),
      is_connected(false),
      file(-1),
      num_axes(0),
      num_buttons(0)
    {
      std::memset(button_state, 0, sizeof(button_state));
      std::memset(name, 0, sizeof(name));
      std::memset(axes, 0, sizeof(axes));
      std::memset(&event, 0, sizeof(event));
    }
  };
  /**
   * @brief Struct to store configuration parameters for the joystick.
   *
   */
  struct Config
  {
    std::string topic_name;  ///< Name of the topic to publish joystick data.
    bool debug;             ///< Print the settings at start and every button message.
    std::string dev;        ///< Joystick device path.
    int autorepeat_rate;    ///< Repeat the last state this often, in Hz. 0: only on changes.
    int coalesce_interval;  ///< Timer period in ms: events within it go out as one message.
    double deadzone;        ///< Part of the stick travel around the centre that counts as 0.
  };

protected:
  /**
   * @brief Timer callback: one round of open, read and publish.
   *
   * Opens the device when it is not connected and warns, at most every few
   * seconds, while it is missing. Then reads the waiting events and publishes
   * when a button or axis changed, or when the autorepeat time is over.
   *
   * @ingroup joystick_methods
   */
  void JoystickUpdate();

  /**
   * @brief Reads input from the joystick file descriptor and processes joystick
   * events.
   *
   * Reads every waiting event without blocking. Buttons are stored as they
   * are. Axes get the deadzone and are scaled to -1..1 with the sign turned, as
   * the ROS joy driver does (stick forward or left is positive). Sets the flags
   * for axis and button events. Closes the device when it was unplugged or
   * when reading fails in any other way, so that no old state is repeated.
   *
   * @param joystick A reference to the Joystick struct containing joystick
   * information.
   * @ingroup joystick_methods
   */
  void ReadJoystickInput(Joystick & joystick);

  /**
   * @brief Opens the joystick device and initializes its properties.
   *
   * Opens exactly the device 'joyPath' in non-blocking mode; it does not search
   * for other devices. If that works it reads the name and the number of axes
   * and buttons, sizes the message to them and marks the joystick as connected.
   * If the device is not there it returns silently and the next round tries again.
   *
   * @param joystick A reference to the Joystick struct to store joystick
   * information.
   * @param joyPath The path of the joystick device to be opened.
   * @ingroup joystick_methods
   */
  void OpenJoystick(Joystick & joystick, const std::string & joyPath);

  /**
   * @brief Close the joystick device and forget its buttons and axes.
   *
   * @param joystick Reference to the Joystick object to be closed.
   * @ingroup joystick_methods
   */
  void CloseJoystick(Joystick & joystick);

private:
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr
    joy_publisher_;  ///< Publisher for joystick messages.
  sensor_msgs::msg::Joy robotone_joy_msg_;     ///< Message to store joystick data.
  rclcpp::TimerBase::SharedPtr update_timer_;  ///< Timer for periodic updates.
  Joystick joystick_;                          ///< Joystick object to manage joystick state.
  Config config_;                              ///< Configuration object to store parameters.
  rclcpp::Time last_pub_;                      ///< When the last message went out.
};
}  // end namespace teleop

}  // end namespace robotone

#endif  // ROBOTONE_JOYSTICK__ROBOTONE_JOYSTICK_HPP_
