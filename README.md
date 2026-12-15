# Joystick-Controlled Three-Actuator Parallel Manipulator
**Inverse Kinematics and Embedded Actuator Control Using Arduino**
## 1. Project Overview

The objective of this project is to develop an embedded control system for a three-actuator parallel mechanism.
The operator controls the desired platform orientation through a two-axis joystick. The desired pitch and yaw angles are then converted into individual actuator displacement commands using an inverse kinematics model.
An Arduino Nano processes the joystick inputs, calculates the required actuator positions, and controls the actuators through relay-based switching circuits. Potentiometers provide position feedback for each actuator.
### Main Features

- Geometric inverse kinematics for a three-actuator parallel mechanism.
- Joystick-based pitch and yaw commands.
- Analog input filtering and dead-zone compensation.
- Individual actuator position calibration.
- Relay-based bidirectional actuator control.

## 2. System Architecture

The system consists of three main subsystems:
1. **Input subsystem:** A two-axis joystick provides operator commands.
2. **Computation subsystem:** An Arduino Nano calculates the desired actuator positions.
3. **Actuation and feedback subsystem:** Three linear actuators are controlled through relay circuits, with potentiometers measuring their positions.

