# ROS 2 Humble ESP32 differential-drive starter

Build and drive a small differential-drive robot, or try the same commands in Gazebo Fortress first. The host code is Python (`rclpy`); the ESP32 runs Arduino micro-ROS. The examples below use **Ubuntu 22.04 and ROS 2 Humble**, not another ROS distribution.

The design follows the ideas in the Hackster tutorials “Micro-ROS on ESP32 using Arduino IDE” and [“Differential drive robot using ROS2 and ESP32”](https://www.hackster.io/amal-shaji/differential-drive-robot-using-ros2-and-esp32-aae289), and [Amal Shaji's diffdrive workspace](https://github.com/amalshaji4540/diffdrive_ws). Dimensions, counts per revolution, and wiring here are explicit assumptions; measure and calibrate your own hardware.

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

Open a terminal. Initialize rosdep once per machine (skip `init` if already initialized):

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

Clone this repository under a different name from the agent workspace, then build its host workspace:

```bash
cd ~
git clone https://github.com/techmech46/microros_ws.git ros2-esp32-diffdrive-starter
cd ~/ros2-esp32-diffdrive-starter/ros2_ws
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
source install/setup.bash
```

The agent workspace `~/microros_ws` and this repository's `~/ros2-esp32-diffdrive-starter/ros2_ws` are distinct directories. If you already cloned elsewhere, substitute your actual path. Add the following lines once to `~/.bashrc` (in this order), then open a **new terminal**:

```bash
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
echo 'source ~/microros_ws/install/local_setup.bash' >> ~/.bashrc
echo 'source ~/ros2-esp32-diffdrive-starter/ros2_ws/install/setup.bash' >> ~/.bashrc
```

Permit serial access and log out and back in for the group change to take effect:

```bash
sudo usermod -aG dialout "$USER"
```

## 3. Flash and test micro-ROS

1. Download the ZIP under **Assets → Source code (zip)** on the [v2.0.8-humble release](https://github.com/micro-ROS/micro_ros_arduino/releases/tag/v2.0.8-humble); this tagged archive includes the precompiled library. In Arduino IDE use **Sketch → Include Library → Add .ZIP Library**, or extract the library into `~/Arduino/libraries/micro_ros_arduino` so that `library.properties` is directly inside that folder. Restart the IDE. See [library instructions](firmware/libraries/README_LIBRARIES.md).
2. Connect the ESP32 with the USB data cable, choose the board and port, open `firmware/01_microros_pubsub_test/01_microros_pubsub_test.ino`, and upload. Close Serial Monitor: only one program may use the serial port.
3. In a terminal, start the agent, replacing the device with the one shown in Arduino IDE (`/dev/ttyACM0` on some boards):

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

## 5. Drive the real robot

1. Stop Gazebo and its launch. With motor power disconnected, open and upload `firmware/02_diffdrive_controller/02_diffdrive_controller.ino`. Close Serial Monitor.
2. Start the agent as in step 3 and press **EN**. Start the description launch in a separate terminal for RViz visualization, disabling its display-only static odometry transform:

   ```bash
   ros2 launch my_bot_description display.launch.py static_odom:=false
   ```

   The controller publishes odometry and the dynamic `odom → base_footprint` transform; the robot state publisher supplies the fixed `base_footprint → base_link` transform. Do not run a separate static `odom → base_footprint` publisher while driving.
3. With the robot raised securely, connect motor power and use teleop as above. Verify forward wheel and odometry directions, then place the robot in a clear, safe area. The controller stops the motors when commands time out; use a physical power switch as an emergency stop.
4. Stop teleop before running **one** autonomous script at a time:

   ```bash
   ros2 run my_bot_control straight_line
   # OR, after the first command finishes:
   ros2 run my_bot_control circle_motion
   ```

   For example, `ros2 run my_bot_control straight_line --ros-args -p target_distance:=0.5` changes the distance in meters. The circle parameters are `linear_speed` (m/s), `radius` (m), and `duration` (seconds). Ctrl-C requests a stop. Odometry drifts; these examples are not obstacle-aware and have no collision avoidance.

See [troubleshooting](docs/troubleshooting.md) for polarity, permissions, and tuning.
