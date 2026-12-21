# robotone_joystick

Reads the gamepad and publishes its sticks and buttons as `sensor_msgs/msg/Joy` on
`/robotone_joystick`. It sends no drive commands: `robotone_teleop` turns the messages into speeds.

It runs where the gamepad is plugged in, normally the PC. Linux only, because it reads the kernel's
joystick device (`/dev/input/js*`). ROS 2 Jazzy, C++.

## Use

For the real robot you do not start it alone. On the PC, this starts the gamepad, the teleop and
RViz together:

```bash
ros2 launch robotone_hardware robotone_remote_launch.py rviz:=true
```

Alone, to check a gamepad:

```bash
ros2 launch robotone_joystick robotone_joystick_launch.py
ros2 topic echo /robotone_joystick        # move a stick: the numbers change
```

| Launch argument | Default | Meaning |
|---|---|---|
| `config_filepath` | `config/xbox_config.yaml` | Another settings file |
| `log_level` | `info` | `debug` for more messages |

## What it publishes

`/robotone_joystick` (`sensor_msgs/msg/Joy`, frame `joy`):

- `axes`: one number per stick direction or trigger, from -1 to 1. Stick forward or to the left is
  positive, as with the ROS `joy` driver. A released trigger is 1, a fully pressed one is -1.
- `buttons`: 1 while pressed, 0 when not.

How many there are comes from the gamepad: the Xbox controller used here has 8 axes and 11 buttons.
Which stick drives and which button enables is set in `robotone_teleop`, not here.

A message goes out whenever something changed, and 10 times a second when nothing did. The robot
uses this to know that the gamepad is still there: when the messages stop, the goal is cancelled and
he stops.

## Settings

`config/xbox_config.yaml`:

| Setting | Value | Meaning |
|---|---|---|
| `topic_name` | `/robotone_joystick` | Topic of the messages. The teleop and the navigation listen to this name |
| `dev` | `/dev/input/by-id/usb-...-joystick` | The gamepad's device, see below |
| `autorepeat_rate` | `10` | Repeat the last state this often, in Hz. `0`: only when something changed |
| `coalesce_interval` | `1` | How often the device is read, in ms. Changes within this time go out as one message |
| `deadzone` | `0.05` | Part of the stick travel around the centre that counts as 0 |
| `debug` | `false` | Print the settings at start and a line for every button message |

`dev` has no default: without it the node does not start. It also refuses to start, and says which
setting is wrong, with a `deadzone` outside 0 to less than 1, a `coalesce_interval` below 1, a
negative `autorepeat_rate`, or a value of the wrong kind (`10.0` where `10` is expected).

### Another gamepad

`dev` holds the name of one particular controller, with its serial number. With another gamepad,
plug it in, look for its name and write it into `dev`:

```bash
ls /dev/input/by-id/ | grep -- '-joystick$'
```

Take the entry that ends in `-joystick`, not `-event-joystick`. Use this by-id name and not
`/dev/input/js0`: the number changes with the other USB devices (on this PC `js0` is the LED
controller of the motherboard).

## When the gamepad is missing

The node keeps running, publishes nothing and prints `Waiting for joystick connection at: ...`
every 5 seconds. It opens the gamepad by itself when it appears. Check then:

- Is it plugged in, and does `ls /dev/input/by-id/` show it?
- Does `dev` in the settings file hold exactly that name?

When reading the gamepad fails in any way, the node closes it, forgets the old stick and button
values and opens it again. It never repeats values from before the fault.

## Files

```plaintext
robotone_joystick/
├── config/xbox_config.yaml                           # Settings
├── include/robotone_joystick/robotone_joystick.hpp   # The node's class
├── launch/robotone_joystick_launch.py                # Starts the node with the settings
├── src/robotone_joystick.cpp                         # Open, read, publish
├── src/robotone_joystick_node.cpp                    # main()
├── test/test_scale_axis.cpp                          # Test of the deadzone and scaling
├── CMakeLists.txt
└── package.xml
```

## Build and check

In the workspace folder:

```bash
colcon build --packages-select robotone_joystick
colcon test --packages-select robotone_joystick && colcon test-result --verbose
```

The tests check the deadzone and scaling arithmetic and the code style. They do not need a gamepad.

## License

GPL-3.0-or-later, see [LICENSE](LICENSE).
