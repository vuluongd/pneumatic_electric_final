# Joystick-Controlled Three-Actuator Parallel Manipulator
**Inverse Kinematics and Embedded Actuator Control Using Arduino**
## 1. Project Overview

This project develops an embedded control system for a three-actuator parallel mechanism.

The operator uses a two-axis joystick to set the desired platform orientation. The system then applies a geometric inverse kinematics model to convert the commanded pitch and yaw angles into the

An Arduino Nano processes the joystick inputs, calculates the required actuator positions, and controls three pneumatic cylinders through relay-operated 5/3-way solenoid valves. A custom position measurement mechanism, consisting of a rack-and-pinion assembly coupled to a rotary potentiometer, provides displacement feedback for each cylinder.
### Main Features

- Geometric inverse kinematics for a three-actuator parallel mechanism.
- Joystick-based pitch and yaw commands.
- Analog input filtering and dead-zone compensation.
- Three-cylinder pneumatic actuation using 5/3-way solenoid valves.
- Custom rack-and-pinion position measurement mechanism.
- Individual actuator position calibration.
- Potentiometer-based position feedback.
- Relay-based bidirectional actuator control.

## 2. System Architecture
The system consists of three main subsystems:
1. **Input subsystem:** The operator uses a two-axis joystick to control the platform's pitch and yaw.
2. **Computation subsystem:** An Arduino Nano processes joystick signals and calculates the required actuator displacements using inverse kinematics.
3. **Actuation and feedback subsystem:** Three pneumatic cylinders are controlled through 5/3-way solenoid valves, while custom potentiometer-based mechanisms measure their positions.
### Hardware Components

| Component | Function |
|---|---|
| Arduino Nano (ATmega328P) | Embedded controller |
| Two-axis joystick | Platform orientation input |
| Pneumatic cylinders MAL16×100 (×3) | Platform actuation |
| 5/3-way solenoid valves (×3) | Pneumatic directional control |
| Multi-turn potentiometers, 10 kΩ (×3) | Actuator position feedback |
| Custom rack-and-pinion mechanisms (×3) | Linear displacement measurement |
| Relay circuits | Bidirectional actuator switching |
| Power supply | Actuator and control power |
| 8-channel relay module| Solenoid valve switching |
| Air compressor and reservoir | Pneumatic power supply |
### Pneumatic Circuit
<p align="center">
    <img src="docs/pneumatic/pneumatic_circuit.png" alt="Pneumatic Diagram" width="800" />
</p>
<p align="center">
    <em>Figure 1. Pnematic Diagram</em>
</p>

## 3. Inverse Kinematic
<p align="center">
    <img src="docs/parallel/parallel_robot.png" alt="The 3-RPS Parallel Robot Mechanism and Its Coordinate Systems" width="800" />
</p>
<p align="center">
    <em>Figure 2. The 3-RPS Parallel Robot Mechanism and Its Coordinate Systems</em>
</p>

The inverse kinematics model calculates the required length of each actuator based on the desired platform orientation.

The mechanism is represented using fixed base attachment points and moving-platform attachment points.

A rotation matrix is used to transform the moving-platform geometry according to the commanded orientation.

The position of each moving attachment point is calculated as:


The rotation matrix of the system is defined as the product of two rotation matrices: one representing rotation about the x-axis by the pitch angle $\alpha$, and the other representing rotation about the y-axis by the yaw angle $\beta$.

```math
T = \begin{bmatrix} \cos\alpha & \sin\alpha\cos\beta & -\cos\alpha\sin\beta \\ 0 & \cos\alpha & -\sin\alpha \\ \sin\beta & -\sin\alpha\cos\beta & \cos\alpha\cos\beta \end{bmatrix}
```
Taking the center of the fix-base (CS1) as the origin, the positions of the joints [A1, A2, A3] are represented by the following matrix.
```math
\mathbf{P}_{t\text{-}CS1} = \left[\mathbf{A}1\,\mathbf{A}2\,\mathbf{A}3\right] = \begin{bmatrix} 0 & \dfrac{\sqrt{3}R}{2} & \dfrac{-\sqrt{3}R}{2} \\ R & \dfrac{-R}{2} & \dfrac{-R}{2} \\ 0 & 0 & 0 \end{bmatrix} \tag{2}
```
Project the move-base (CS2) onto the plane containing the fix-base, and consider a coordinate system with the center of the fix-base as the origin. The joint positions of CS2 can then be determined.
```math
\mathbf{P}_{t\text{-}CS2} = \left[\mathbf{B}1\,\mathbf{B}2\,\mathbf{B}3\right] = \begin{bmatrix} 0 & \dfrac{\sqrt{3}r}{2} & \dfrac{-\sqrt{3}r}{2} \\ r & \dfrac{-r}{2} & \dfrac{-r}{2} \\ 0 & 0 & 0 \end{bmatrix} \tag{3}
```
As $\alpha$ and $\beta$ vary over a certain range, the required displacement of each cylinder is determined by the following equation, where $i$ denotes the corresponding cylinder index (matching the column indices of the matrices above), $h$ is the distance between the two plates, and $k$ is the unit vector along the z-axis.
```math
\Delta L^{(i)} = \left\| \left( \mathbf{T} \times \mathbf{P}_{t\text{-}cs1}^{(i)} + h \times \mathbf{k} \right) - \mathbf{P}_{b\text{-}cs1}^{i} \right\| - L_n
```
```math
L_n = sqrt((R-r)^2+h^2)
```