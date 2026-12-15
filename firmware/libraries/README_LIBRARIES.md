# Firmware libraries and setup

These sketches target the **DOIT ESP32 DEVKIT V1** with the
**Arduino-ESP32 2.x** core. The diff-drive sketch uses the core 2.x LEDC API
(`ledcSetup`, `ledcAttachPin`, and `ledcWrite`).

## Install micro-ROS for Arduino

Use the official [`v2.0.8-humble` release](https://github.com/micro-ROS/micro_ros_arduino/releases/tag/v2.0.8-humble), which matches this ROS 2 Humble workspace. That release has **no separately attached binary assets**. Download GitHub's automatically generated **Source code (zip)** archive from the release page; it includes the precompiled ESP32 library under `src/esp32`.

Extract the **entire archive** into `~/Arduino/libraries/micro_ros_arduino/`.
The Arduino library root must directly contain `library.properties` (not be
nested inside another extracted folder), and the archive's `src/esp32` content
must remain in place beneath it. For example, after extraction verify that
`~/Arduino/libraries/micro_ros_arduino/library.properties` exists. Do not copy
only `src/esp32` or look for a separate ESP32 binary asset. Restart Arduino
IDE after installing the library.

The precompiled library must provide message headers and type support for
`std_msgs`, `geometry_msgs`, `nav_msgs`, `builtin_interfaces`, and `tf2_msgs`.
The diff-drive controller publishes `tf2_msgs/TFMessage` on `/tf`; rebuild the
library with `tf2_msgs` enabled if your installed `src/esp32` package does not
include that type. Do not put desktop ROS packages in the Arduino libraries
directory.

Select **DOIT ESP32 DEVKIT V1** and the correct serial port in Arduino IDE, then
open and upload one sketch at a time:

- `01_microros_pubsub_test/01_microros_pubsub_test.ino`
- `02_diffdrive_controller/02_diffdrive_controller.ino`

The sketches use the library's default serial transport. Run a matching agent
on the ROS 2 Humble host, for example:

```sh
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
```

Replace the example device path and serial settings as appropriate. The host
must run the ROS 2 nodes that publish `/cmd_vel` and, when needed,
`robot_state_publisher`.

## Pub/sub GPIO test

The first sketch publishes incrementing `std_msgs/Int32` messages on
`/esp32_pub` every 1000 ms and subscribes to `std_msgs/Int32` on `/esp32_led`.
On GPIO 2, value `1` turns the LED on and value `0` turns it off; other values
leave the LED unchanged.

## Differential-drive interface

The controller subscribes to `geometry_msgs/Twist` on `/cmd_vel`, publishes
encoder odometry on `/odom`, and publishes the matching dynamic
`odom -> base_footprint` transform on `/tf`. The fixed
`base_footprint -> base_link` transform belongs in the host-side URDF and is
provided by `robot_state_publisher`; do not publish another copy from the
microcontroller. The ROS entities use the default reliable, volatile QoS:
`/cmd_vel` is compatible with standard teleop publishers, and `/odom` is
compatible with the default `rclpy` subscription QoS.

The firmware synchronizes its clock with the agent using
`rmw_uros_sync_session` at startup and timestamps ROS messages with
`rmw_uros_epoch_nanos`. It does not perform periodic blocking clock resyncs.
Reliable `/odom` and `/tf` publishes each have a 20 ms XRCE session timeout,
so publishing to a lost agent cannot block the control loop for the full
500 ms command-watchdog interval. If `/cmd_vel` has not arrived for 500 ms, or
the ROS executor/publishers report a transport error, the motors are stopped.
It waits for an agent during startup but does not automatically recreate the
ROS entities after a runtime disconnect; restart the board after restoring the
agent.

### Wiring and safety

The controller assumes a dual H-bridge with forward, backward, and PWM enable
inputs for each motor, plus quadrature encoder A/B outputs. It uses these
exact ESP32 pins:

| Signal | Left | Right |
|---|---:|---:|
| Forward | GPIO 26 | GPIO 33 |
| Backward | GPIO 27 | GPIO 32 |
| PWM enable | GPIO 25 | GPIO 5 |
| Encoder A | GPIO 18 | GPIO 23 |
| Encoder B | GPIO 21 | GPIO 15 |

Use a driver whose input polarity and PWM-enable wiring match the sketch.
Connect ESP32 and driver grounds; never power motors from the ESP32 regulator.
Check driver voltage/current ratings and ensure encoder outputs are ESP32-safe
3.3 V, using level shifting when necessary. GPIO 5 and GPIO 15 are ESP32 boot
strapping pins: verify the driver and encoder circuitry do not impose
unintended strap levels during reset or prevent boot. GPIO 2 is also a strapping
pin; account for the attached LED/board circuitry.

During first tests, raise and secure the wheels, keep a hardware emergency stop
within reach, and verify the driver's behavior when PWM is zero and both
direction inputs are low. Add a hardware enable/standby interlock or power
disconnect where needed. Software watchdogs do not replace an emergency stop,
current limiting, or mechanical safeguards.

### Geometry, encoder and PID calibration

The configured geometry and encoder scales are `WHEEL_SEPARATION_M = 0.1`,
`WHEEL_RADIUS_M = 0.02`, and 1055 ticks per wheel revolution for each side.
The encoder interrupt counts both transitions of channel A (x2 decoding);
confirm that the installed encoder/gearbox produces 1055 such counts per
output-wheel revolution. If the encoder specification instead gives x4
quadrature counts, convert it to the count convention used by this sketch
before setting the constants.

The wheel velocity PID controllers use:

| Wheel | Kp | Ki | Kd |
|---|---:|---:|---:|
| Left | 1.8 | 5.0 | 0.1 |
| Right | 2.25 | 5.0 | 0.1 |

Each controller measures wheel speed in m/s and emits signed PWM duty fraction
from -1 to 1. Thus Kp is duty-fraction per (m/s), Ki is duty-fraction per
metre, and Kd is duty-fraction per (m/s per second). The integral is clamped
and conditionally integrated to prevent windup at the duty limits; derivative
is taken on measured speed to avoid setpoint kick. Gains are hardware-specific:
start with wheels raised, then tune conservatively under load without exceeding
the motor/driver ratings. For a nonzero target, nonzero PID outputs below
`MIN_PWM_DUTY` are raised to that duty to overcome the motors' static PWM
deadzone. A zero wheel target always produces zero PWM and resets that wheel's
integral; a timed-out command also stops both motors. Start by measuring the
lowest duty that reliably turns each wheel under its expected load and set
`MIN_PWM_DUTY` just above that threshold. Tune each side separately, increase
Kp for tracking response, Ki only enough to remove steady-state speed error,
and Kd cautiously to damp oscillation. If low-speed motion surges or the motor
oscillates at rest, lower the minimum duty and retune gains; never use the
minimum-duty floor to hide a polarity or encoder-scale error.
`MAX_LINEAR_SPEED_MPS`, `MAX_ANGULAR_SPEED_RPS`, and `MAX_WHEEL_SPEED_MPS`
limit and proportionally scale wheel targets while preserving curvature. PWM
is 30 kHz at 8-bit resolution.

Check and calibrate signs with the wheels raised:

1. Command a small positive `/cmd_vel.linear.x`. Both wheels should turn
   forward; flip only the affected `*_MOTOR_POLARITY` if a motor is reversed.
2. Roll each wheel forward by hand and inspect `/odom`. If forward rotation
   reports negative distance, flip only that side's `*_ENCODER_POLARITY`.
3. A positive `angular.z` must produce counter-clockwise yaw viewed from above.
   Confirm this with the TF and odometry frames before floor testing.

Forward ROS x is forward, y is left, and positive yaw is counter-clockwise.
Wheel targets are `v - w * separation / 2` on the left and
`v + w * separation / 2` on the right. Odometry uses signed encoder distance;
linear units are m/s and angular units are rad/s. Verify scale, signs, PID
response, and watchdog behavior before allowing free movement.
