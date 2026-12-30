# SMS/STS Servo ROS 2 Demo Overview

This package is a separate educational demo. See the [development roadmap](DEVELOPMENT_ROADMAP.md) for the progression from one-joint position control to multi-servo protocol exercises.

## Verified one-joint path

The one-joint hardware path has been verified with an ESP32 running `sms-sts-driver` and a servo at ID 1. The ROS 2 node connected over USB serial, requested feedback with `READ 1`, parsed the returned `STATE` line, published `/joint_states`, and allowed `robot_state_publisher` to publish the `base_link` to `servo_flange` transform used by RViz.

Launch the hardware path with the device currently assigned by Linux:

```sh
ros2 launch sms_sts_demo display_one_drive.launch.py \
  use_hardware:=true \
  servo_id:=1 \
  serial_port:=/dev/ttyUSB1
```

Send a position command in radians:

```sh
ros2 topic pub --once /servo/command std_msgs/msg/Float64 "{data: 1.0}"
```

The node converts the ROS command to the firmware command:

## Grouped two-drive velocity control

Launch the two-drive hardware path with both servo IDs configured:

```sh
ros2 launch sms_sts_demo display_two_drives.launch.py \
  use_hardware:=true \
  serial_port:=/dev/ttyUSB0 \
  left_servo_id:=1 \
  right_servo_id:=2
```

The grouped topic uses SI units in this order:

```text
[left_wheel_joint, right_wheel_joint]
```

Publish both wheel velocities in rad/s:

```sh
ros2 topic pub --once /servos/velocities \
  std_msgs/msg/Float64MultiArray \
  "{data: [1.0, 1.0]}"
```

The node sends one `SET_VELOCITIES` request for both configured servo IDs.
The firmware writes the two servo commands sequentially and applies its
500 ms per-servo watchdog. A message with the wrong number of values is
rejected and does not send a partial command. Individual and grouped velocity
topics use a last-command-wins policy. The node logs a warning when control
changes from one input source to the other.

The grouped ROS 2 path and command-source arbitration were verified with the
two-drive ESP32 setup on 2026-12-30. Invalid-array, missing-acknowledgement
and out-of-range-array checks were also verified. Missing-acknowledgement and
stale-response tests remain part of the software verification work.

```text
MOVE 1 <raw_position> 1500 50
```

With the current demo defaults, `0.0` radians maps to approximately raw position `2048`, and the allowed command range is `-pi` to `+pi` radians. The conversion direction is configured by `raw_ticks_per_rad` and is currently negative.

Check the resulting topics with:

```sh
ros2 topic echo /joint_states
ros2 topic echo /tf
```

PlatformIO Monitor, Minicom and the ROS node must not use the ESP32 serial device at the same time. During verification, PlatformIO Monitor held the port and prevented the ROS node from receiving feedback; closing it resolved the problem.

This demo is split into two repositories because two different computers are involved:

- `sms-sts-driver`
  - Runs on the ESP32.
  - Talks directly to the Waveshare SMS/STS servo bus.
  - Uses Arduino, PlatformIO, and the `SCServo` library.
  - Owns low-level servo commands such as position, speed, voltage, temperature, and bus communication.

- `sms_sts_demo`
  - Runs on the ROS 2 computer.
  - Talks to the ESP32 over USB serial.
  - Publishes ROS joint state data for RViz.
  - Subscribes to a ROS command topic and converts radians into raw servo ticks.

## Velocity and two-drive operation

Both displays start with simulated joint sliders. Add `use_hardware:=true` to replace the sliders with serial feedback. Run only one hardware launch per serial port.

| Launch file | Default ID | Joint | Position (rad) | Speed (rad/s) |
|---|---:|---|---|---|
| display_one_drive.launch.py | 1 | wheel_joint | /servo/command | /servo/speed |
| display_two_drives.launch.py | 1 | left_wheel_joint | /left_servo/command | /left_servo/speed |
| display_two_drives.launch.py | 2 | right_wheel_joint | /right_servo/command | /right_servo/speed |

For one drive, run the following in another terminal after starting the hardware launch. The publication rate is 10 Hz and the commanded speed is 1 rad/s.

```sh
ros2 topic pub -r 10 /servo/speed std_msgs/msg/Float64 "{data: 1.0}"
```

For two drives, start the shared bridge with the actual USB device.

```sh
ros2 launch sms_sts_demo display_two_drives.launch.py use_hardware:=true serial_port:=/dev/ttyUSB0
```

Check `ros2 topic echo /joint_states --once` for both joint names before commanding motion. Use separate terminals for the two streams with the flanges free to turn.

```sh
ros2 topic pub -r 10 /left_servo/speed std_msgs/msg/Float64 "{data: 1.0}"
ros2 topic pub -r 10 /right_servo/speed std_msgs/msg/Float64 "{data: 1.0}"
```

Each Float64 sample sends one `SPEED` command. Stop the corresponding publisher with Ctrl+C before switching modes. The firmware requests zero speed after 500 ms without updates per ID. To explicitly request zero on the left, run

```sh
ros2 topic pub --once /left_servo/speed std_msgs/msg/Float64 "{data: 0.0}"
```

The default signed scale maps 1 rad/s to approximately −652 raw units. The bridge sends zero for nonfinite speed or a raw magnitude above 3400. See the [bench measurements](DEVELOPMENT_ROADMAP.md#d1--one-joint-velocity-demonstration) for calibration limits.

## One-drive position data flow

- ROS 2 command path:
  - User publishes a command:
    - Topic: `/servo/command`
    - Type: `std_msgs/msg/Float64`
    - Unit: radians
  - `sms_sts_one_joint_node` receives the command.
  - The node converts radians to raw servo position ticks.
  - The node sends a serial command to the ESP32:
    - `MOVE <id> <position> <velocity> <acceleration>`
  - The ESP32 receives `MOVE`.
  - The ESP32 calls `SmsStsDriver`.
  - `SmsStsDriver` sends the command to the servo bus.

- ROS 2 feedback path:
  - `sms_sts_one_joint_node` sends a serial read request:
    - `READ <id>`
  - The ESP32 reads the servo state.
  - The ESP32 replies with one serial line:
    - `STATE <id> position=<raw> speed=<raw> voltage=<v> temperature=<c> moving=<0|1> valid=<0|1> reachable=<0|1> last_update_ms=<ms>`
  - The ROS 2 node parses the `STATE` line.
  - The node publishes:
    - Topic: `/joint_states`
    - Type: `sensor_msgs/msg/JointState`
  - `robot_state_publisher` uses `/joint_states` and the URDF to publish TF.
  - RViz displays the moving servo flange.

## ESP32 Firmware Repository

- Location:
  - `/home/ecarrasc/workspaces/git/sms-sts-driver`

- Important files:
  - `platformio.ini`
    - Defines the ESP32 PlatformIO project.
    - Uses the Arduino framework.
    - Depends on `SCServo@1.0.1`.
    - Uses C++17.
  - `include/SmsStsDriver.hpp`
    - Declares the low-level SMS/STS driver API.
    - Defines:
      - `SmsStsDriver`
      - `ServoState`
      - `ServoCommand`
      - `ControlMode`
      - `DriverState`
  - `src/SmsStsDriver.cpp`
    - Implements direct communication with the servo bus.
    - Uses:
      - `Arduino.h`
      - `SCServo.h`
      - ESP32 UART pins
    - Starts the servo bus with:
      - RX pin: `18`
      - TX pin: `19`
      - Servo bus baudrate: `1000000`
  - `src/main.cpp`
    - Implements the USB serial command interface used by ROS 2.
    - Registers servo IDs `1` and `2`.
    - Parses commands from the PC.

## ESP32 Serial Commands

- Position command:
  - Format:
    - `MOVE <id> <position> <velocity> <acceleration>`
  - Example:
    - `MOVE 1 4000 1500 50`
  - Meaning:
    - Servo ID: `1`
    - Raw target position: `4000`
    - Raw motion velocity: `1500`
    - Acceleration: `50`
  - Firmware behavior:
    - Sets servo to position mode.
    - Stores a position command in the driver.
    - Writes the command to the servo.

- Velocity command:
  - Format:
    - `SPEED <id> <speed> <acceleration>`
  - Example:
    - `SPEED 2 1500 50`
    - `SPEED 1 -1500 50`
  - Firmware behavior:
    - Sets servo to velocity mode.
    - Sends signed speed command.

- Position mode command:
  - Format:
    - `POSITION_MODE <id>`
  - Example:
    - `POSITION_MODE 1`

- Read command:
  - Format:
    - `READ <id>`
  - Example:
    - `READ 1`
  - Example response:
    - `STATE 1 position=4093 speed=0 voltage=11.90 temperature=39.00 moving=0 valid=1 reachable=1 last_update_ms=29746`

## ROS 2 Repository

- Location:
  - `/home/ecarrasc/workspaces/git/sms_sts_demo`

- Important files:
  - `urdf/one_joint_servo.urdf.xacro`
    - Describes the one-servo robot model.
    - Links:
      - `base_link`
      - `servo_case`
      - `servo_flange`
    - Joint:
      - `wheel_joint`
  - `rviz/sms_sts.rviz`
    - RViz configuration.
    - Displays the robot model and TF.
  - `launch/display_one_drive.launch.py`
    - Starts the visual demo.
    - Can run either simulated GUI mode or real hardware mode.
  - `src/sms_sts_one_joint_node.cpp`
    - ROS 2 C++ hardware bridge node.
    - Opens the ESP32 serial port.
    - Sends `MOVE` and `READ` commands.
    - Parses `STATE` responses.
    - Publishes `/joint_states`.

## ROS 2 Node Responsibilities

- `sms_sts_one_joint_node` does not talk directly to the SMS/STS servo bus.
- It does not include:
  - `Arduino.h`
  - `SCServo.h`
  - `SmsStsDriver.hpp`
- It only talks to the ESP32 over Linux serial.
- It converts:
  - ROS command in radians
  - to raw servo ticks
- It converts:
  - raw servo feedback ticks
  - to ROS joint position in radians

## Important ROS 2 Topics

- Command topic:
  - Name: `/servo/command`
  - Type: `std_msgs/msg/Float64`
  - Unit: radians
  - Example:
    - `ros2 topic pub /servo/command std_msgs/msg/Float64 "{data: 1.0}" --once`

- Joint state topic:
  - Name: `/joint_states`
  - Type: `sensor_msgs/msg/JointState`
  - Published by:
    - `sms_sts_one_joint_node` in hardware mode
    - `joint_state_publisher_gui` in GUI mode

- Robot description:
  - Name: `/robot_description`
  - Used by RViz RobotModel display.

## Launch Modes

- GUI-only mode:
  - Does not use hardware.
  - Uses `joint_state_publisher_gui`.
  - Good for checking URDF and RViz.
  - Command:
    - `ros2 launch sms_sts_demo display_one_drive.launch.py`

- Hardware mode:
  - Uses the ESP32 and real servo.
  - Starts `sms_sts_one_joint_node`.
  - Does not start the GUI slider.
  - Command:
    - `ros2 launch sms_sts_demo display_one_drive.launch.py use_hardware:=true`

- Hardware mode with explicit serial port:
  - Example:
    - `ros2 launch sms_sts_demo display_one_drive.launch.py use_hardware:=true serial_port:=/dev/ttyUSB0`

- Hardware mode with slower polling:
  - Useful if the ESP32 serial parser is overloaded.
  - Example:
    - `ros2 launch sms_sts_demo display_one_drive.launch.py use_hardware:=true update_rate_hz:=50.0 state_request_timeout_ms:=150`

## Build Steps

- Build the ROS 2 package:
  - `cd /home/ecarrasc/workspaces/ros2_ws`
  - `source /opt/ros/jazzy/setup.zsh`
  - `colcon build --packages-select sms_sts_demo`
  - `source install/setup.zsh`

- Launch RViz with hardware:
  - `ros2 launch sms_sts_demo display_one_drive.launch.py use_hardware:=true`

- Send a command:
  - `ros2 topic pub /servo/command std_msgs/msg/Float64 "{data: 1.0}" --once`

- Check feedback:
  - `ros2 topic echo /joint_states`

## Unit Conversion

- The ROS 2 node assumes:
  - Raw center position: `2048`
  - Raw range: `0` to `4095`
  - One full turn: approximately `4095` ticks
  - Default scale:
    - `-4095 / (2*pi)` ticks per radian
    - The negative sign maps positive ROS rotation to the physical servo's
      positive rotor direction.

- Raw to radians:
  - `position_rad = (raw_position - raw_center) / raw_ticks_per_rad`

- Radians to raw:
  - `raw_position = raw_center + position_rad * raw_ticks_per_rad`

- If the commanded physical direction is opposite to the desired ROS direction:
  - Reverse the sign of `raw_ticks_per_rad`.

- If RViz zero does not match the real flange zero:
  - Adjust `raw_center`.

## Common Problems

A connection log confirms the port opened. If feedback times out, close other serial clients and verify the selected IDs. With ROS stopped, check `READ 1` and `READ 2` individually. Firmware 4e4e01d attempts registration at startup. A failed registration can cause persistent read failures. Reflashing restored feedback during one test, but the cause was not isolated.

- RViz says no transform from `servo_flange` to `base_link`:
  - `/joint_states` is probably missing.
  - Check:
    - `ros2 topic echo /joint_states`
  - The ESP32 must answer `READ <id>` with a valid `STATE ...` line.

- RViz shows the servo but it does not move:
  - The read path works, but the command path may be wrong.
  - Confirm the ROS node sends:
    - `MOVE <id> <position> <velocity> <acceleration>`
  - Confirm the ESP32 serial monitor accepts the same command.

- The servo moves but RViz is delayed:
  - Increase `update_rate_hz`.
  - Increase RViz frame rate.
  - Do not flood the ESP32 with too many `READ` requests.

- The servo stops reacting after increasing update rate:
  - The ESP32 may be overloaded by repeated `READ` commands.
  - Lower the polling rate:
    - `update_rate_hz:=50.0`
  - Increase request timeout:
    - `state_request_timeout_ms:=150`

- RViz movement does not match physical movement:
  - Calibrate:
    - `raw_center`
    - `raw_ticks_per_rad`
  - Direction can be inverted by making `raw_ticks_per_rad` negative.

## Teaching Summary

- The ESP32 is the hardware controller.
- The ROS 2 computer is the robot software layer.
- The serial protocol is the boundary between them.
- The firmware should stay responsible for direct servo bus communication.
- The ROS 2 node should stay responsible for ROS topics, units, URDF state, and RViz integration.
- Keeping this separation makes it easier to extend the demo later to:
  - a differential drive robot
  - odometry
  - `ros2_control`
