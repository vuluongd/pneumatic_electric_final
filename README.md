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
| --- | --- |
| Arduino Nano (ATmega328P, CH340) | Embedded controller |
| Two-axis joystick with button | Platform orientation input, calibration trigger |
| Pneumatic cylinders MAL16×100 (×3) | Platform actuation (bore 16 mm, rod 6 mm, stroke 100 mm) |
| 5/3-way solenoid valves (×3) | Directional control with a hold (stop) position |
| Throttle valves (×6) | Cylinder speed adjustment |
| Multi-turn potentiometers, 10 kΩ (×3) | Stroke feedback |
| 3D-printed rack and pinion (×3) | Converts linear stroke to potentiometer rotation |
| 8-channel relay module (active LOW) | Switches the solenoid valves |
| Cardan joints 6×8 mm and KFL08 bearings (×3) | Low-cost substitute for ball joints between cylinders and platform |
| Switching power supply | Valve and control power |
| Air compressor GL-15L (15 L tank, up to 0.8 MPa) | Compressed air supply |
### Mechanical Design
<p align="center">
    <img src="docs/cad/potentiometer_based_measurement.png" alt="potentiometer-based mechanisms" width="800" />
</p>
<p align="center">
    <em>Figure 1. CAD model of the custom position measurement mechanism</em>
</p>
<p align="center">
    <img src="docs/cad/robot_3_rps.png" alt="potentiometer-based mechanisms" width="800" />
</p>
<p align="center">
    <em>Figure 2. Robot 3 RPS</em>
</p>
### Pneumatic Circuit
<p align="center">
    <img src="docs/pneumatic/pneumatic_circuit.png" alt="Pneumatic Diagram" width="800" />
</p>
<p align="center">
    <em>Figure 3. Pnematic Diagram</em>
</p>

### Wiring (as used in src/main.cpp)
| Signal | Arduino Nano pin | Notes |
| --- | --- | --- |
| Joystick X (yaw) | `A6` | analog only pin |
| Joystick Y (pitch) | `A7` | analog only pin |
| Joystick button | `D2` | `INPUT_PULLUP`, pressed = LOW |
| Potentiometer, cylinder 1 / 2 / 3 | `A0` / `A1` / `A2` | |
| Cylinder 1 relays (A = extend, B = retract) | `D6`, `D4` | |
| Cylinder 2 relays (A = extend, B = retract) | `D8`, `D3` | |
| Cylinder 3 relays (A = extend, B = retract) | `D7`, `D5` | |
 
The relay module is **active LOW**:
 
| Relay A | Relay B | Valve state |
| --- | --- | --- |
| LOW | HIGH | Cylinder extends |
| HIGH | LOW | Cylinder retracts |
| HIGH | HIGH | Valve centre position, cylinder holds |
 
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
\mathbf{P}_{t\text{-}CS1} = \left[\mathbf{A}1\,\mathbf{A}2\,\mathbf{A}3\right] = \begin{bmatrix} 0 & \dfrac{\sqrt{3}R}{2} & \dfrac{-\sqrt{3}R}{2} \\ R & \dfrac{-R}{2} & \dfrac{-R}{2} \\ 0 & 0 & 0 \end{bmatrix}
```
Project the move-base (CS2) onto the plane containing the fix-base, and consider a coordinate system with the center of the fix-base as the origin. The joint positions of CS2 can then be determined.
```math
\mathbf{P}_{t\text{-}CS2} = \left[\mathbf{B}1\,\mathbf{B}2\,\mathbf{B}3\right] = \begin{bmatrix} 0 & \dfrac{\sqrt{3}r}{2} & \dfrac{-\sqrt{3}r}{2} \\ r & \dfrac{-r}{2} & \dfrac{-r}{2} \\ 0 & 0 & 0 \end{bmatrix}
```
As $\alpha$ and $\beta$ vary over a certain range, the required displacement of each cylinder is determined by the following equation, where $i$ denotes the corresponding cylinder index (matching the column indices of the matrices above), $h$ is the distance between the two plates, and $k$ is the unit vector along the z-axis.
```math
\Delta L^{(i)} = \left\| \left( \mathbf{T} \times \mathbf{P}_{t\text{-}cs1}^{(i)} + h \times \mathbf{k} \right) - \mathbf{P}_{b\text{-}cs1}^{i} \right\| - L_n
```
```math
L_n = sqrt((R-r)^2+h^2)
```
$L_n$ is the cylinder length with the platform level (α = β = 0). The factor 10 converts the geometry (in cm) to mm, and the offset +50 puts the level position at mid-stroke of the 100 mm cylinder. The result is clamped to 0–100 mm.

Geometry used in the firmware: R = 35, r = 20, h = 26.5 (cm).

## 4. Angle Limit
The report used ±60°, but with this geometry that asks for strokes of up to about 300 mm, three times what the cylinder can do. The usable range was computed by sweeping the joystick square and recording the minimum and maximum target stroke:
 
| Angle limit (pitch and yaw) | Target stroke range | Fits the 0–100 mm stroke |
| --- | --- | --- |
| ±10° | 13 to 94 mm | yes (used in firmware) |
| ±11° | 10 to 99 mm | just |
| ±12° | 7 to 104 mm | no |
| ±15° | 0 to 118 mm | no |
| ±60° | 0 to 303 mm | no |

The firmware therefore uses `PITCH_LIMIT = YAW_LIMIT = 10°` and also clamps each target stroke to 0–100 mm.

## 4. Stroke Measurement and Calibration
 
### Sensor
 
A rack on the piston drives a 25-tooth pinion (pitch circle diameter ≈ 25 mm). Over 100 mm of stroke the pinion turns about 1.27 turns (457°), so a multi-turn potentiometer is needed. The stroke is recovered from the analog reading:
 
```
length [mm] = (analog - analog_min) / (analog_max - analog_min) * 100
```
 
The usable analog span is narrow (about 120 counts, so one ADC count is roughly 0.8 mm) and it shifts between runs with temperature and mounting. This is why the controller uses a ±1 mm tolerance and why calibration runs every time.
 
### Dynamic calibration
 
Press the joystick button once after power-up. The sequence takes roughly 8 seconds:
 
1. **Phase 1 (extend):** all cylinders are driven to full extension. After 3.5 s, 10 readings (20 ms apart) are averaged to get `analogMax`.
2. **Phase 2 (retract):** all cylinders are driven back. After 5.5 s from the start, 10 readings are averaged to get `analogMin`.
3. **Validation:** each cylinder needs `analogMin > 0`, `analogMax > 0` and `analogMin < analogMax`. If any check fails, the data is discarded and the system returns to idle (press the button again).
4. **Done:** valves are centred, the current position becomes the target, and joystick control is enabled.
 
## 5. Control Algorithm
 
The main loop (`src/main.cpp`) works as follows:
 
1. Debounce the joystick button; a press starts calibration (only while idle).
2. While calibrating, run `calibrateCylinders()`.
3. Once calibrated, every 50 ms:
   - read joystick X/Y (average of 10 samples) and apply a dead zone of ±100 counts around the centre (512);
   - normalise to −1…1 and scale to pitch/yaw (±10°);
   - compute the target stroke of each cylinder with the inverse kinematics (clamped to 0–100 mm);
   - for each cylinder compare the measured stroke with the target: extend if it is more than 1 mm short, retract if it is more than 1 mm over, otherwise hold.
 
This is simple on/off (bang-bang) control with a tolerance band, not PID.
 
Serial output (9600 baud) prints the system state, calibration progress and joystick/angle values for debugging.
 
## 6. Repository Structure
 
```
.
├── src/main.cpp               Main firmware (calibration, IK, control)
├── test/                      Hardware test sketches (not automated unit tests)
│   ├── inversekinematic.cpp   Joystick to stroke targets, printed on serial (no actuation)
│   ├── joystick_test.cpp      Raw joystick and button values
│   ├── pot_test.cpp           Raw reading of one potentiometer
│   ├── pot_value.cpp          Moving average of the three potentiometers
│   └── pot_value2.cpp         Potentiometer reading converted to mm with fixed end values
├── docs/                      Figures used in this README
├── dienthuykhibaocao _final.pdf   Full project report (Vietnamese)
└── platformio.ini             PlatformIO configuration
```
 
The sketches in `test/` define their own `setup()`/`loop()` and use their own pin assignments and geometry constants. To try one, copy it over `src/main.cpp` (or into a separate PlatformIO environment) and check its pins against the wiring table above.
 
## 7. Build and Upload
 
Requirements: [PlatformIO](https://platformio.org/) (VS Code extension or CLI).
 
```bash
pio run -e oldnano                 # build
pio run -e oldnano -t upload       # upload to the Nano
pio device monitor -b 9600         # serial monitor
```
 
- The environment targets `nanoatmega328`, the Nano with the **old bootloader**. For a Nano with the new bootloader, switch to `nanoatmega328new` in `platformio.ini`.
- `upload_port` and `monitor_port` are set to `/dev/ttyUSB0` (Linux). Change them to your port (for example `COM3` on Windows) or remove them to let PlatformIO auto-detect.
 
## 8. How to Operate
 
1. Connect the compressed air (the valves and compressor are rated up to 0.8 MPa) and power the electronics.
2. Keep the joystick centred and press its button to calibrate; wait for `Calibration complete!` on the serial monitor.
3. Move the joystick to tilt the platform; release it to return to the level position.
4. Keep hands clear of the platform: the cylinders move whenever the joystick is deflected.
 
## 9. Bill of Materials
 
| Item | Qty | Cost (VND) |
| --- | --- | --- |
| Cylinder MAL 16×100 | 3 | 240,000 |
| Throttle valve | 6 | 75,000 |
| 5/3 solenoid valve | 3 | 240,000 |
| Potentiometer (10 kΩ multi-turn) | 3 | 165,000 |
| Cylinder mounts | 3 | 80,100 |
| KFL08 bearings | 3 | 49,500 |
| Cardan joint 6×8 | 3 | 111,000 |
| 8-channel relay module | 1 | 80,000 |
| Arduino Nano | 1 | 80,000 |
| Joystick | 1 | 40,000 |
| Power supply | 1 | 150,000 |
| 3D-printed rack and pinion set | 1 set | 75,000 |
| Laser-cut base plates | 1 | 70,000 |
| Wires, fittings | | 50,000 |
| **Total (per report)** | | **about 1,505,600** |
 
## 10. Results and Limitations
 
- Position error of each cylinder is about 1 mm, which does not cause a visible angle error on the platform.
- The analog span of the potentiometers is narrow and changes from run to run, hence the dynamic calibration.
- On/off control with a tolerance band is workable but not optimal; a PID or PWM-based scheme would give smoother motion.
- The Arduino Nano's ADC is noisy and its compute power is limited; a PLC or an embedded computer would be a better controller.
- The mechanical assembly is not yet rigid enough.
- There is no hardware safety cut-off: if a potentiometer fails, the corresponding cylinder is not stopped by the firmware. Add an emergency stop before using the robot unattended.
 
### Possible improvements
 
- PID or PWM control, a better stroke sensor (wider analog span, or a linear sensor).
- Safety features: sensor-range check, motion timeout, emergency stop.
- Model the real 3-RPS centre motion in the kinematics and measure the angle error with an IMU.
 
### Demo
[link](https://youtube.com/shorts/PK6L1JMeYO8?si=mYDTdRKiefYSVo2V)