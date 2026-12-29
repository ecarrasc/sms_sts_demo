# SMS/STS ROS 2 demo development roadmap

## Purpose

`sms_sts_demo` is a separate educational ROS 2 package. It demonstrates how a ROS 2 computer can communicate with SMS/STS servos through the ESP32 firmware in [`sms-sts-driver`](https://github.com/ecarrasc/sms-sts-driver).

It is not the production RMRE hardware driver. Its purpose is to make the transport, unit conversion, feedback and visualization easy to inspect and extend in lessons.

## Current handoff state

The independent [`sms-sts-driver`](https://github.com/ecarrasc/sms-sts-driver) remains the source of truth for ESP32 firmware, servo-bus communication and the host-facing serial protocol. This package is the ROS 2-side protocol test harness and educational client. RMRE will later implement a separate `ros2_control` hardware adapter; that adapter must not be developed by copying this package or the firmware.

The shared serial node supports one or multiple joints. Both displays default to GUI mode.
D1 positive speed measurements and D2 initial bench observations are recorded below. Calibration and independent stop tests remain open.

```text
sms_sts_demo
  educational ROS 2 nodes and RViz demonstrations

sms-sts-driver
  ESP32 firmware and ST3215 bus driver

rmre_dev
  robot-specific ros2_control integration and commissioning
```

## D0 — One-joint position demonstration — verified

Implemented and verified with the ESP32 firmware and one connected servo:

- ROS 2 `Float64` position command.
- Radian-to-raw-position conversion.
- ASCII `MOVE` command over USB serial.
- ESP32 feedback request using `READ`.
- Parsing of `STATE` responses.
- Publishing `sensor_msgs/msg/JointState`.
- RViz visualization of the one-joint model.

Verification used the hardware launch with the serial device supplied explicitly. The ROS node connected to the ESP32, received valid `STATE` responses, published `/joint_states`, and supplied the joint state required for the `base_link` to `servo_flange` TF chain in RViz. A ROS command was accepted and the servo moved to the corresponding position:

```sh
ros2 topic pub --once /servo/command std_msgs/msg/Float64 "{data: 1.0}"
```

The current conversion uses `raw_center=2048`, `raw_min=0`, `raw_max=4095` and a default ROS command range of `-pi` to `+pi` radians. Therefore `0.0` radians maps to approximately raw position `2048`. The configured direction is negative, so positive ROS angles map toward lower raw positions. These are demo conversion settings and are not RMRE wheel calibration or hardware safety limits.

During verification, PlatformIO Monitor was still holding the serial port and prevented the ROS node from receiving feedback. Closing PlatformIO Monitor resolved the issue. Only one serial client should own the ESP32 port at a time. The launch should use the persistent device alias once the host udev rule is installed; `/dev/ttyUSB1` was the working device during this test.

## D1 — One-joint velocity demonstration

Run `ros2 launch sms_sts_demo display_one_drive.launch.py use_hardware:=true`.
Publish Float64 radians to /servo/command or rad/s to /servo/speed.
Stream velocity at 10 Hz. Each sample sends one SPEED command. Send zero to stop.
Publisher loss leaves the firmware's 500 ms watchdog to stop the drive.
Use one command source per drive. The demo assumes raw speed in ticks/s and
uses the signed position scale for feedback and commands. Verify against timed
encoder displacement before relying on this scale. Check both signs, zero and timeout.

### Bench observations — 2026-12-29

The operator measured flange speed with a Jaquet analog tachometer. Expected RPM equals commanded rad/s × 60 / (2π).

| Command (rad/s) | Expected RPM | Jaquet RPM |
|---:|---:|---:|
| 1.0 | 9.55 | 10 |
| 2.0 | 19.10 | ~20 |
| 3.0 | 28.65 | 30 |
| 4.0 | 38.20 | 40 |
| 5.0 | 47.75 | 50 |

The readings suggest roughly 4.7% higher speed than requested. Meter resolution, calibration, load and repeatability were not recorded. Keep the current scale pending timed encoder comparisons. Verify reverse motion, explicit zero, publisher loss and RViz tracking separately.

## D2 — Multi-servo demonstration

Run `ros2 launch sms_sts_demo display_two_drives.launch.py use_hardware:=true`.
The shared node owns one serial port. The left_servo_id and right_servo_id
arguments default to 1 and 2. Each prefix (/left_servo and /right_servo)
provides /command and /speed as in D1. GET_STATES responses must include
both IDs between matching STATES and END_STATES before publishing /joint_states.
Commands remain individual MOVE and SPEED writes. Grouped writes remain D3 work.

For other inventories supply parallel ROS parameter arrays servo_ids, joint_names,
topic_prefixes and optionally ticks_per_rad (signed per joint) to sms_sts_one_joint_node.
Firmware 4e4e01d registers and reports only IDs 1 and 2. More drives require
extending registration, polling, state reporting and STOP in firmware.

### Verification status

Virtual serial tests exercised speed routing and combined feedback with one, two and four IDs. The four-ID run passed in isolation after the first run received no messages.

The operator reported similar mechanical whine on both drives, slightly louder at higher speeds and absent at zero. The cause remains unconfirmed. The Jaquet readings above cover a single drive.

Next, verify each physical ID against its joint, compare both measured speeds and test independent stopping by ending one stream while the other continues. Check position control and feedback for both IDs.

## D3 — Versioned ASCII protocol demonstration

The node matches sequence IDs for `GET_STATES` and times out pending requests. Remaining work includes

- `ACK` and `ERROR` responses.
- `SET_VELOCITIES` for grouped actuator updates.
- Review single-state sequencing. Firmware currently uses `READ <id>`.
- Explicit `STOP`.
- Bounded parsing and request timeouts.
- Host-side tests for malformed, rejected and delayed responses.

The ASCII format is retained because students can inspect it with a serial terminal. The protocol semantics should be stable independently of the eventual wire encoding.

## D4 — Multi-servo RViz demonstration

The two-drive model and independent GUI sliders were visually checked. Hardware mode uses the same model. Remaining checks include
- Multiple joint feedback transforms.
- Visual confirmation of direction and calibration.
- Demonstration of command acknowledgement and feedback delay.

## D5 — Optional binary transport

Only after the ASCII protocol has been measured and tested:

- Add framed packets with version, message type, sequence, length and CRC.
- Preserve the same command and response semantics as the ASCII protocol.
- Demonstrate recovery from corrupted and partial frames.

## D6 — Educational exercises

Possible exercises include:

- Inspect a serial command and match it to the firmware API.
- Convert radians to raw servo position units.
- Convert raw speed feedback to rad/s.
- Add a second servo.
- Implement sequence matching.
- Handle timeout and invalid feedback.
- Compare readable ASCII framing with binary framing.

Exercises must remain independent of private RMRE packages and must not expose private assessment solutions.

## Scope boundary

The demo package owns ROS 2 topics, simple serial clients, educational conversions and RViz examples. It does not own RMRE wheel kinematics, odometry, robot safety, hardware commissioning or the ST3215 bus implementation.
