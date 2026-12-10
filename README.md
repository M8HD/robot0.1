# robot0.1
# robot0.1 — Autonomous Line-Following Robot Controller

A C++ robot controller designed for differential-drive line-following simulation (Webots / e-puck) and embedded robotics prototyping.

## Overview
`robot0.1` implements downward-facing ground sensor processing and differential wheel kinematics to detect, track, and recover a path line in simulation before deploying control logic to physical hardware.

## Repository Structure
- `my_controller.cpp` — Main C++ control loop handling sensor readings, line-tracking logic, and motor velocity commands.
- `README.md` — Project overview and setup instructions.

## Key Features
- **Sensor-Based Line Detection:** Reads downward ground sensors to estimate lateral deviation from the track.
- **Differential-Drive Kinematics:** Adjusts left and right wheel velocities smoothly for straight segments and turns.
- **Line-Recovery Logic:** Executes search maneuvers if the robot loses contact with the line.
- **Hardware-Ready Architecture:** Structured to transition cleanly from simulation to microcontroller-based robots (Arduino / ESP32).

## Getting Started
1. Open your simulation environment (such as **Webots**) and load a differential-drive robot world with ground sensors enabled.
2. Assign `my_controller.cpp` as the robot's C++ controller.
3. Build the controller and run the simulation to observe line tracking and recovery behavior.

## Roadmap
- [ ] Add PID closed-loop tuning parameters
- [ ] Integrate real-time telemetry logging
- [ ] Port control logic to physical ESP32/Arduino hardware
