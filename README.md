# BitBot1: ROS 2 Humble ESP32 differential-drive robot

Build and drive a small differential-drive robot, or try the same commands in Gazebo Fortress first. The host code is Python (`rclpy`); the ESP32 runs Arduino micro-ROS. The examples below use **Ubuntu 22.04 and ROS 2 Humble**, not another ROS distribution.


## 0. Install the prerequisites

1. Install [Ubuntu 22.04.5 LTS Desktop](https://releases.ubuntu.com/22.04/) and [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Complete the locale and ROS apt repository setup in the ROS guide before running:

   ```bash
   sudo apt update && sudo apt install -y ros-humble-ros-gz ros-humble-teleop-twist-keyboard ros-humble-xacro ros-humble-joint-state-publisher-gui ros-humble-robot-localization python3-colcon-common-extensions python3-rosdep2 python3-pip
   sudo apt install -y git ros-humble-rqt-graph
   ```

2. Install [Visual Studio Code](https://code.visualstudio.com/). Once `code` is available in your terminal, install the optional extensions:

   ```bash
   for extension in ms-python.python ms-vscode.cpptools ms-iot.vscode-ros twxs.cmake; do
     code --install-extension "$extension"
   done
   ```

3. Install [Arduino IDE 2.x](https://www.arduino.cc/en/software). In **File → Preferences → Additional Boards Manager URLs**, add:

   ```text
   https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
   ```

   In Boards Manager install **esp32 by Espressif Systems 2.0.17** (the sketches use the 2.x LEDC API); choose **DOIT ESP32 DEVKIT V1** under Tools → Board. Select the actual serial port under Tools → Port.

## 1. Hardware and wiring

| Item | Quantity | Notes |
|---|---:|---|
| DOIT ESP32 DevKit V1 | 1 | 3.3 V GPIO |
| L298N dual H-bridge module | 1 | Remove ENA and ENB jumpers for PWM |
| N20 DC gearmotor with quadrature encoder | 2 | Wheels, 20 mm radius assumed |
| Caster wheel and chassis | 1 each | Supports the third contact point |
| Battery pack | 1 | 7.4–12 V, subject to motor and L298N ratings |
| Micro-USB **data** cable | 1 | For flashing and serial micro-ROS |

Power **off and disconnect the battery and USB** while wiring. Check your motor, encoder, battery, and driver ratings before connecting: a 7.4–12 V battery is only appropriate if the motors and driver can safely handle it. Use a properly fused/switched motor supply. Power the ESP32 by USB or a suitable regulated supply, not directly from the motor battery. Follow your specific L298N module's regulator/jumper instructions; do not connect two 5 V supplies together. Connect **ESP32 GND, L298N GND and battery negative together**. Connect each motor to its driver output pair.

| Function | ESP32 | Connect to |
|---|---|---|
| Left forward / reverse | GPIO 26 / GPIO 27 | L298N IN1 / IN2 |
| Left enable (PWM) | GPIO 25 | L298N ENA, jumper removed |
| Left encoder A / B | GPIO 18 / GPIO 21 | Left encoder A / B; A is interrupt |
| Right forward / reverse | GPIO 33 / GPIO 32 | L298N IN3 / IN4 |
| Right enable (PWM) | GPIO 5 | L298N ENB, jumper removed |
| Right encoder A / B | GPIO 23 / GPIO 15 | Right encoder A / B; A is interrupt |
| Motor outputs | — | Left OUT1/OUT2; right OUT3/OUT4 |
| Supply | — | Battery + to L298N motor supply; battery − to common GND |

Supply the encoders at their specified voltage and ensure **all encoder outputs reaching the ESP32 are 3.3 V safe**. If an encoder outputs 5 V, use suitable level shifters; never apply 5 V to an ESP32 GPIO. Confirm encoder pull-up requirements from its datasheet. GPIO 5 and 15 are ESP32 boot-strapping pins: external circuitry must not force incompatible levels during reset. GPIO 2 is the onboard LED on the assumed board.

The firmware assumes 0.1 m between wheel centers, 0.02 m wheel radius, and 1055 counted A-channel edges per wheel revolution. Encoder specifications differ: measure actual counts with one wheel revolution and adjust the constants if necessary. Check signs and tune the controller with the wheels **off the ground** first. Stop the robot immediately if motion is unexpected.

## 2. Build the micro-ROS agent and this workspace

Open a terminal. Source ROS 2 and verify that the ROS 2 CLI is available:

```bash
source /opt/ros/humble/setup.bash
ros2 --help
```

Initialize rosdep once per machine (skip `init` if already initialized):

```bash
sudo rosdep init
rosdep update
source /opt/ros/humble/setup.bash
mkdir -p ~/microros_ws/src
cd ~/microros_ws
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
source install/local_setup.bash
```

Verify that the agent is available:

```bash
ros2 pkg prefix micro_ros_agent
```

Clone this repository under a different name from the agent workspace, then build its host workspace:

```bash
cd ~
git clone -b microros_humble https://github.com/techmech46/microros_ws.git microros_humble
cd ~/microros_humble/ros2_ws
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
source install/setup.bash
```

Check that the robot packages are available:

```bash
ros2 pkg prefix my_bot_description
ros2 pkg prefix my_bot_gazebo
ros2 pkg prefix my_bot_control
```

The agent workspace `~/microros_ws` and this repository's `~/microros_humble/ros2_ws` are distinct directories. If you already cloned elsewhere, substitute your actual path. In each new terminal, source the environments in order:

```bash
source /opt/ros/humble/setup.bash
source ~/microros_ws/install/local_setup.bash
source ~/microros_humble/ros2_ws/install/setup.bash
```

Alternatively, add the following lines **once** to `~/.bashrc` (in this order), then open a **new terminal**:

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'source ~/microros_ws/install/local_setup.bash' >> ~/.bashrc
echo 'source ~/microros_humble/ros2_ws/install/setup.bash' >> ~/.bashrc
```

Permit serial access and log out and back in for the group change to take effect:

```bash
sudo usermod -aG dialout "$USER"
```

Check `groups` after logging back in. Avoid repeatedly sourcing different workspace overlays; conflicting overlays can select unexpected packages.

## 3. Flash and test micro-ROS

1. Download the ZIP under **Assets → Source code (zip)** on the [v2.0.8-humble release](https://github.com/micro-ROS/micro_ros_arduino/releases/tag/v2.0.8-humble); this tagged archive includes the precompiled library. In Arduino IDE use **Sketch → Include Library → Add .ZIP Library**, or extract the library into `~/Arduino/libraries/micro_ros_arduino` so that `library.properties` is directly inside that folder. Restart the IDE. See [library instructions](firmware/libraries/README_LIBRARIES.md).
2. Connect the ESP32 with the USB data cable, choose the board and port, open `firmware/01_microros_pubsub_test/01_microros_pubsub_test.ino`, and upload. Close Serial Monitor: only one program may use the serial port.
3. Find the device and start the serial agent using one of the methods in [USB serial communication](#usb-serial-communication). For example:

   ```bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
   ```

   Press the ESP32 **EN** reset button after the agent starts. Keep this terminal running.
4. In a second sourced terminal:

   ```bash
   ros2 topic echo /esp32_pub
   # In another terminal, turn LED on, then off:
   ros2 topic pub --once /esp32_led std_msgs/msg/Int32 "{data: 1}"
   ros2 topic pub --once /esp32_led std_msgs/msg/Int32 "{data: 0}"
   ```

   `/esp32_pub` should count once per second. If it does not, see [troubleshooting](docs/troubleshooting.md).

### USB serial communication

Connect the ESP32 using a USB **data** cable. Find its stable device path, if available:

```bash
ls /dev/serial/by-id/*
```

In a sourced terminal, start the agent using the actual path shown above. The identifier below is an example, not necessarily your device:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
```

Alternatively, use the actual port shown in Arduino IDE, such as **one** of these:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
# Or, for a different device:
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

Keep the agent terminal running and press ESP32 **EN** after starting it. Close Serial Monitor first. Match the agent's serial configuration, including baud rate, to the firmware; use `ros2 run micro_ros_agent micro_ros_agent serial --help` to inspect available options.

### Wi-Fi / UDP communication

For a robot running **Wi-Fi-enabled micro-ROS firmware**, source the environments and start the agent on the computer:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

1. Connect the robot and computer to the same network and identify the computer's reachable IP address with `hostname -I`.
2. Configure the robot's Wi-Fi-enabled firmware with the network credentials, that computer IP address, and UDP port `8888`. The firmware's micro-ROS transport must be UDP, not serial.
3. Allow UDP port `8888` through the computer's firewall if needed, power the robot from a suitable regulated supply, and start or restart the firmware. Keep the agent terminal running and check for the client connection.
4. In another sourced terminal, inspect the robot's topics as described below.

**Important:** The sketches in this repository currently select serial transport; starting the UDP agent alone will not make them wireless. Wi-Fi operation requires separately configured Wi-Fi-capable firmware. Never commit network credentials or connect the motor battery directly to the ESP32.

### Inspect ROS 2 nodes and topics

After the agent and robot connect, use another sourced terminal:

```bash
ros2 node list
ros2 node info /esp32_diffdrive
ros2 topic list
ros2 topic list -t
ros2 topic info /cmd_vel
ros2 topic info /odom
```

The drive firmware subscribes to `/cmd_vel` (`geometry_msgs/msg/Twist`) and publishes `/odom` (`nav_msgs/msg/Odometry`) and `/tf`. To monitor data and the node graph, run each command in its own sourced terminal; stop `echo` or `hz` with Ctrl-C:

```bash
ros2 topic echo /odom
```

```bash
ros2 topic hz /odom
```

```bash
ros2 run rqt_graph rqt_graph
```

Replace `/odom` with another topic from `ros2 topic list` when needed. The test sketch uses `/esp32_pub` and `/esp32_led` instead of the drive topics.

## 4. Visualize and simulate

In a new sourced terminal show the model in RViz2:

```bash
ros2 launch my_bot_description display.launch.py
```

Close that launch before starting the simulation to avoid duplicate TF publishers. In another sourced terminal:

```bash
ros2 launch my_bot_gazebo gazebo.launch.py
```

Wait for the robot to spawn and the simulation clock to start. In separate sourced terminals inspect the graph and drive:

```bash
ros2 run rqt_graph rqt_graph
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15
```

Focus the teleop terminal: lowercase `i` drives forward, `j` and `l` turn, `,` reverses, and `k` stops. **Press `k` to stop**: Gazebo retains the last command after key release. The hardware watchdog stops after 0.5 seconds without a new command, so hold a movement key (keyboard repeat must be enabled) or press it repeatedly. Press Ctrl-C to exit. Gazebo and real hardware use `/cmd_vel` (`geometry_msgs/msg/Twist`), `/odom` (`nav_msgs/msg/Odometry`), and the TF chain `odom → base_footprint → base_link`. Run **either** simulation **or** the real robot, not both in the same ROS domain: they publish the same topics and frames.

| Key | Movement |
|---|---|
| `i` / `,` | Forward / backward |
| `j` / `l` | Turn left / right |
| `u` / `o` | Forward-left / forward-right |
| `m` / `.` | Backward-left / backward-right |
| `k` | Stop |

## 5. Drive the real robot

### Before you power the real robot

**Battery and motor power**

- Check the motor voltage rating. Many N20 motors are rated 6 V, and this firmware can drive up to 100% PWM. The L298N drops roughly 2 V or more, so choose the battery from your motor and driver datasheets; a 12 V supply can damage 6 V motors.
- Check that the battery and L298N can supply the current of both motors, including stall current.
- Fit a fuse and a main power switch on the battery positive lead. Check polarity before connecting.
- Charge lithium batteries only with a matching charger, never below their minimum voltage. Do not use swollen or damaged cells, and protect terminals from shorts.

**Powering the ESP32**

- Never connect the battery directly to the ESP32.
- On the bench, power it from USB. Untethered, use a regulated 5 V supply (such as a buck converter) on **VIN/5V** and GND. Set and measure its output before connecting. Never put 5 V on the **3V3** pin.
- Do not connect USB and an external 5 V supply together unless your board is documented to support it.
- The L298N 5 V output is only suitable if your module's jumper setting and current rating allow it.
- If the ESP32 resets or disconnects when motors start, check for voltage dips. A separate regulator or a 470–1000 µF capacitor (with correct polarity and voltage rating) across its 5 V input can help.

**Wiring**

- Join battery negative, L298N GND and ESP32 GND.
- Remove the ENA and ENB jumpers.
- Power the encoders so their outputs never exceed 3.3 V, after checking their minimum supply voltage.
- Keep motor wires away from encoder wires, and secure all connectors and the battery.

**Power-on order and testing**

1. Raise the wheels and switch motor power off.
2. Power the ESP32, start the agent and press **EN**.
3. Confirm `/odom` is publishing, then switch on motor power. Keep hands clear.
4. Check motor and encoder directions at low speed before driving on the floor.
5. To shut down, stop motion, switch off motor power first, then the ESP32.

Watch for hot motors, driver or wires, and switch off immediately if anything overheats or smells.

### Drive steps

1. Stop Gazebo and its launch. With motor power disconnected, open and upload `firmware/02_diffdrive_controller/02_diffdrive_controller.ino`. Close Serial Monitor.
2. Start the agent as in step 3 and press **EN**. Start the description launch in a separate terminal for RViz visualization, disabling its display-only static odometry transform:

   ```bash
   ros2 launch my_bot_description display.launch.py static_odom:=false
   ```

   The controller publishes odometry and the dynamic `odom → base_footprint` transform; the robot state publisher supplies the fixed `base_footprint → base_link` transform. Do not run a separate static `odom → base_footprint` publisher while driving.
3. With the robot raised securely, connect motor power and use teleop as above. Verify forward wheel and odometry directions, then place the robot in a clear, safe area. The controller stops the motors when commands time out; use a physical power switch as an emergency stop.
4. Stop teleop before running **one** autonomous script at a time, as described below.

### Straight-line and circle programs

Run these from a sourced terminal with the agent and robot connected, or in Gazebo instead of the physical robot. Keep the area clear and a physical power switch accessible; neither program detects obstacles or avoids collisions. Stop teleop and all other velocity publishers before running either program.

The [straight-line program](ros2_ws/src/my_bot_control/my_bot_control/straight_line.py) waits for `/odom`, then drives forward until odometry reports the target distance. Its defaults are 1.0 m and 0.15 m/s:

```bash
ros2 run my_bot_control straight_line
```

For example, to request 0.5 m at 0.10 m/s:

```bash
ros2 run my_bot_control straight_line --ros-args -p target_distance:=0.5 -p linear_speed:=0.10
```

The program stops if odometry times out. Odometry drift and stopping distance affect the actual distance travelled.

After the first program exits, the [circle program](ros2_ws/src/my_bot_control/my_bot_control/circle_motion.py) can be run separately:

```bash
ros2 run my_bot_control circle_motion
```

Its defaults are 0.15 m/s, 0.5 m radius, and 21 seconds. Set `linear_speed` (m/s), `radius` (m), and `duration` (seconds) as needed:

```bash
ros2 run my_bot_control circle_motion --ros-args -p linear_speed:=0.10 -p radius:=0.3 -p duration:=19.0
```

Circle motion is time-based; actual motion may not form a closed circle. Ctrl-C requests a stop for either program. After changing workspace code, rebuild and source it again:

```bash
cd ~/microros_humble/ros2_ws
colcon build --symlink-install --packages-select my_bot_control
source install/setup.bash
```

## 6. Typical operating terminals

Source the environments in each terminal, then use separate terminals for the following:

| Terminal | Purpose | Command |
|---|---|---|
| 1 | Agent over USB | `ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0` |
| 1, alternative | Agent over Wi-Fi, with compatible firmware | `ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888` |
| 2 | Inspect robot topics | `ros2 topic list` |
| 3 | Keyboard control | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| 4 | Physical robot visualization | `ros2 launch my_bot_description display.launch.py static_odom:=false` |
| 5, optional | Node graph | `ros2 run rqt_graph rqt_graph` |

Use the actual USB device path. For simulation, stop the physical robot and its visualization launch first, then run `ros2 launch my_bot_gazebo gazebo.launch.py` in a sourced terminal.

For normal physical operation, connect or power the robot, start the matching agent, reset the firmware, confirm the agent connection and expected topics, then start visualization or **one** motion command. Monitor the robot and stop it immediately if motion is unexpected.

## 7. Troubleshooting

See [troubleshooting](docs/troubleshooting.md) for polarity, permissions, and tuning.

| Problem | Check |
|---|---|
| Agent or robot package not found | Build the correct workspace and source the ROS, agent, and robot environments in order. |
| USB device missing or permission denied | Check the data cable and device path; join `dialout` and log in again. |
| Agent has no client or robot topics | Check firmware transport, USB port/baud rate or Wi-Fi IP/port, network and firewall; restart firmware after starting the agent. |
| Robot does not respond to teleop | Check `/cmd_vel`, its message type, the subscriber, and the robot's motor power. |
| RViz or Gazebo does not work | Check the relevant package and launch file, URDF and TF; avoid running simulation and hardware in the same ROS domain. |
