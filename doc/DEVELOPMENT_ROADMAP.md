# SMS/STS ROS 2 demo development roadmap

## Purpose

`sms_sts_demo` is a separate educational ROS 2 package. It demonstrates how a ROS 2 computer can communicate with SMS/STS servos through the ESP32 firmware in [`sms-sts-driver`](https://github.com/ecarrasc/sms-sts-driver).

It is not the production RMRE hardware driver. Its purpose is to make the transport, unit conversion, feedback and visualization easy to inspect and extend in lessons.

## Current handoff state

The independent [`sms-sts-driver`](https://github.com/ecarrasc/sms-sts-driver) remains the source of truth for ESP32 firmware, servo-bus communication and the host-facing serial protocol. This package is the ROS 2-side protocol test harness and educational client. RMRE will later implement a separate `ros2_control` hardware adapter; that adapter must not be developed by copying this package or the firmware.

The current package contains a one-joint serial client and URDF/RViz model. The next useful step is to extend the demo around the finalized v0.5 multi-servo protocol and the intended drive model, then record the exact driver/protocol revision used for the test. Do not treat the demo's conversions or timeout behavior as RMRE hardware safety limits.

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

Planned evidence:

- ROS 2 velocity command path.
- ASCII `SPEED` command.
- Raw speed to rad/s conversion verified independently.
- Stop command and command-timeout demonstration.
- RViz visualization of measured motion.

## D2 — Multi-servo demonstration

Planned evidence:

- Configurable servo-ID inventory.
- More than one joint in one ROS 2 node.
- Batch state requests and multiple `JointState` entries.
- Position and velocity operation for multiple servos.
- Direction and unit calibration per actuator.

The first target is the two-actuator DD-O arrangement. The node design should not assume exactly two servos so that four-actuator demonstrations remain possible.

## D3 — Versioned ASCII protocol demonstration

Planned protocol concepts:

- Sequence IDs.
- `ACK` and `ERROR` responses.
- `SET_VELOCITIES` for grouped actuator updates.
- `GET_STATE` and `GET_STATES`.
- Explicit `STOP`.
- Bounded parsing and request timeouts.
- Host-side tests for malformed, rejected and delayed responses.

The ASCII format is retained because students can inspect it with a serial terminal. The protocol semantics should be stable independently of the eventual wire encoding.

## D4 — Multi-servo RViz demonstration

Planned evidence:

- A configurable two-servo robot model.
- Position-mode and velocity-mode launch profiles.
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
