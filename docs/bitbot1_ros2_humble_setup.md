# BitBot1 Setup and Operation (ROS 2 Humble)

This guide gives the repository-specific procedure for building and running the BitBot1-style ESP32 differential-drive robot on Ubuntu 22.04 with ROS 2 Humble. The firmware and commands documented here use USB serial. For wiring, firmware installation, encoder calibration, and autonomous examples, see the [repository README](../README.md); for common failures, see [troubleshooting](troubleshooting.md).

> **Safety:** Test with the wheels raised before placing the robot on the floor. Keep a physical motor-power switch accessible. Disconnect motor power before changing wiring. The software stop is not an emergency stop.

## 1. Prepare ROS 2 and workspaces

Install ROS 2 Humble Desktop by following the [official Ubuntu installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), then install the tools and packages used by this repository:

```bash
sudo apt update
sudo apt install -y python3-rosdep2 python3-pip python3-colcon-common-extensions \
  ros-humble-ros-gz ros-humble-teleop-twist-keyboard ros-humble-xacro \
  ros-humble-joint-state-publisher-gui ros-humble-robot-localization \
  ros-humble-rqt-graph git
```

Initialize rosdep once per computer (skip `init` if it is already initialized), then create and build the micro-ROS agent workspace:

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

Clone and build this robot repository in a **separate** workspace; do not clone it into `~/microros_ws`:

```bash
cd ~
git clone -b microros_humble https://github.com/techmech46/microros_ws.git microros_humble
cd ~/microros_humble/ros2_ws
rosdep install --from-paths src --ignore-src -y --rosdistro humble
colcon build --symlink-install
```

In each terminal used below, source the base ROS installation, then the agent and robot overlays in this order:

```bash
source /opt/ros/humble/setup.bash
source ~/microros_ws/install/local_setup.bash
source ~/microros_humble/ros2_ws/install/setup.bash
```

## 2. Flash the robot firmware

Install the Humble-compatible micro-ROS Arduino library and upload the repository's firmware following the [firmware instructions](../README.md#3-flash-and-test-micro-ros). Use the `02_diffdrive_controller` sketch for driving the physical robot. Close Arduino Serial Monitor after upload; it and the agent cannot use the serial port simultaneously.

Add serial-device access if needed, then log out and back in:

```bash
sudo usermod -aG dialout "$USER"
```

Find the device name. Prefer `/dev/serial/by-id/` when present; otherwise use the port shown by Arduino IDE, commonly `/dev/ttyUSB0` or `/dev/ttyACM0`:

```bash
ls /dev/serial/by-id/
```

## 3. Start the micro-ROS Agent and check communication

In Terminal 1, source the workspaces as above and start the serial agent using the actual device path:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0
```

Replace `/dev/ttyUSB0` with the device found in the prior step. Keep the agent running, then press the ESP32 **EN** reset button. Check the agent output for a client connection.

In Terminal 2, source the workspaces and verify the robot's topics:

```bash
ros2 topic list
ros2 topic echo /odom
ros2 topic info /cmd_vel
```

The controller uses `/cmd_vel` (`geometry_msgs/msg/Twist`) for velocity commands and publishes `/odom` (`nav_msgs/msg/Odometry`) and the dynamic `odom -> base_footprint` transform.

## 4. Visualize the robot

For the physical robot, start the robot description and RViz in a sourced terminal:

```bash
ros2 launch my_bot_description display.launch.py static_odom:=false
```

The controller owns the dynamic odometry transform while the robot runs. Do not start a second publisher for `odom -> base_footprint`.

## 5. Drive the robot

With the robot safely raised, motor power connected, and the agent running, open a sourced terminal and start keyboard teleoperation:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15
```

Use lowercase `i` to move forward, `,` to reverse, `j`/`l` to turn, and `k` to stop. Focus the teleop terminal. Check wheel direction and odometry before setting the robot on the floor. The hardware watchdog stops the motors when commands time out; keep the physical power switch accessible.

## 6. Run Gazebo instead of the physical robot

Stop the physical robot/agent before running simulation. In a sourced terminal, launch Gazebo:

```bash
ros2 launch my_bot_gazebo gazebo.launch.py
```

Run teleoperation in another sourced terminal using the command in section 5. Gazebo retains the last velocity command, so press `k` to stop before exiting teleop. Do not run Gazebo and the real robot together in the same ROS domain; both publish the same topics and frames.

## Notes

- This repository's documented firmware path is USB serial. Use UDP/Wi-Fi only if the installed firmware is specifically configured for that transport and its agent settings match.
- `my_bot_description`, `my_bot_gazebo`, and the other package names are this repository's actual packages, not placeholders.
- For connection, permissions, TF, and motor/encoder troubleshooting, see [troubleshooting](troubleshooting.md).
