# vsa_teleoperation

This package is responsible for teleoperating the vehicle by receiving commands from a Joystick transmitter and converting them to the vehicle actuators driver.

## Features
- Receives commands from a Joystick transmitter
- Converts Joystick commands to actuator driver signals
- ROS message definition for Sbus protocol
- Modular driver implementation for serial communication

## Usage
1. Build the package using catkin or colcon:
   ```bash
   cd ~/humble_ws
   colcon build --packages-select vsa_teleoperation
   ```
2. Run the teleoperation node:
   ```bash
   ros2 run vsa_teleoperation vsa_teleoperation_node
   ```
