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

## D3 — Versioned ASCII protocol and grouped motor control

**Objective** — Verify a readable, versioned serial contract for grouped velocity control and feedback ahead of RMRE M5.

Firmware revision `4e4e01d` includes initial `SET_VELOCITIES`, `GET_STATES`, `PING` and `STOP` handlers. The demo already matches batch feedback sequence IDs and times out pending requests. It still sends individual velocity commands.

### D3.1 — Protocol specification — documented

See `sms-sts-driver/doc/v0.5_multi_servo_serial_protocol.md` for the wire contract, example exchange and D3.2 verification record.

- Documented v0.5 command syntax, response framing, sequence IDs, acknowledgements and error codes.
- Defined startup, timeout, explicit stop and recovery behavior, including partial bus-write failures.
- Retained D0–D2 commands and documented how single-servo `READ <id>` relates to sequenced batch feedback.

### D3.2 — ESP32 firmware (`sms-sts-driver`) — implemented and bench verified

On 2026-12-30 the firmware build and simulated bus tests passed. The operator confirmed grouped feedback, same and opposite grouped motion, continuous 10 Hz commands, watchdog stopping, explicit STOP and recovery in Minicom with IDs 1 and 2. After restart, confirm the serial device and use only one serial client at a time.

The D3.2 acceptance checks are complete. D3.3 is the active software task.

- Validate the entire `SET_VELOCITIES` request before changing modes or writing commands. Reject malformed input, duplicate or unregistered IDs and speeds outside model limits.
- Bound input parsing, report consistent `ACK` and `ERROR` results and verify `GET_STATES` framing and feedback validity.
- Improve registration and communication recovery without replaying stale motion commands. Avoid redundant mode writes.
- Preserve the independent 500 ms velocity watchdogs and verify explicit `STOP` across the configured inventory.

### D3.3 — ROS 2 integration (`sms_sts_demo`)

Initial grouped velocity support is implemented in the existing multi-joint
node. `display_two_drives.launch.py` exposes `/servos/velocities` as a
`Float64MultiArray` in the configured joint order. The node converts each
rad/s value using its configured `ticks_per_rad` and sends one
`SET_VELOCITIES` request containing the complete inventory. The package builds
successfully with `colcon build --packages-select sms_sts_demo --symlink-install`.

The node matches grouped acknowledgements and errors by sequence ID and times
out an unacknowledged grouped command. Individual and grouped velocity inputs
use a last-command-wins policy, with a warning when control changes source.
The operator verified grouped same-direction and opposite-direction commands
and the command-source arbitration with the real ESP32 on 2026-12-30. The
operator also verified wrong-length and out-of-range grouped arrays. These
were rejected before serial transmission. The remaining D3.3 work is stale
response handling and deterministic protocol-mock tests.

- Add the proposed `/servos/velocities` topic using `std_msgs/msg/Float64MultiArray` in rad/s. Require one value per actuator in configured inventory order.
- Apply each actuator's signed conversion and send one serial request per group. Keep individual position and velocity topics and define how competing commands are handled.
- Match acknowledgements and errors by sequence ID. Detect missing responses and stale feedback. (Grouped command acknowledgement matching is implemented.)

With default IDs and scales, the proposed mapping for `[1.0, 1.0]` and sequence 42 is

```text
SET_VELOCITIES 2 1 -652 2 -652 42
ACK 42 applied
```

### D3.4 — Verification

- Exercise equal, opposite and unequal two-motor velocities, explicit stop and publisher loss.
- Test malformed requests, invalid IDs, rejected commands, delayed or missing responses, communication loss and recovery.
- Verify four-actuator operation with a protocol mock. Record physical two-drive results separately.
- Measure command latency, feedback frequency and the time between motor updates. Use these results to assess whether synchronized bus writes are needed.

### D3.5 — Documentation and RMRE handoff

- Publish the finalized v0.5 specification in the driver documentation and update the demo guide and roadmap.
- Record tested revisions, commands, measurements, failures and limitations. Identify the protocol guarantees and remaining dependencies for RMRE M5.

D3 keeps ASCII commands inspectable in a serial terminal. One grouped USB request still produces sequential servo-bus writes. Synchronized bus writes, binary transport and the RMRE `ros2_control` adapter remain outside D3.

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
