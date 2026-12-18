# Closed-Loop Mobile Navigation Robot (ROS 2)

A closed-loop differential-drive mobile navigation robot built on **Raspberry Pi + ROS 2**, featuring **MPU6050 IMU** state estimation, **PID** heading/velocity control, **RPi Camera** visual navigation (OpenCV / AprilTags), **HC-SR04 Ultrasonic** safety override, and live **RViz2** visualization.

> **Project Status (Dec 18, 2026):** Hardware chassis and L298N/sensor wiring completed; Phase 1 (ROS 2 setup & `/cmd_vel` motor driver) in progress. Target MVP ship date: **December 28, 2026**.

---

## Architecture Overview

See [DESIGN.md](DESIGN.md) for the full system architecture, GPIO pinout, ROS 2 topic/TF2 graph, kinematics, and safety FSM.

```text
Sensors (MPU6050 IMU, RPi Camera, HC-SR04 Ultrasonic)
        │
        ▼
  State Estimation & Perception (Odometry + OpenCV/AprilTag + Range)
        │
        ▼
  Navigation FSM & Local Planner (SEARCH → APPROACH → AVOID → STOP)
        │  (/cmd_vel: geometry_msgs/Twist)
        ▼
  Closed-Loop PID + Diff-Drive Kinematics → L298N PWM Motor Driver
```

## Hardware Stack
- **Compute:** Raspberry Pi (Ubuntu Server 64-bit + ROS 2) + Laptop (RViz2 visualization)
- **Actuation:** 2× TT Geared DC Motors + L298N Dual H-Bridge Motor Driver
- **State Estimation:** MPU6050 6-axis IMU (I2C)
- **Perception & Safety:** Raspberry Pi Camera (CSI) + HC-SR04 Ultrasonic Sensor (5V→3.3V divider)

## Sprint Roadmap
- **Phase 1 — Foundation & Kinematics:** RPi Ubuntu + ROS 2 setup, differential-drive kinematics, `/cmd_vel` motor driver node, minimal URDF + `TF2`.
- **Phase 2 — Closed-Loop State & Control:** MPU6050 IMU node, `nav_msgs/Odometry` + `odom → base_link` `TF2`, closed-loop PID heading/velocity control, RViz2 path trail.
- **Phase 3 — Vision & Safety FSM:** RPi Camera calibration, OpenCV/AprilTag target detection, Ultrasonic safety override, `SEARCH → APPROACH → AVOID → STOP` FSM.
- **Phase 4 — Local Planning & Ship:** Pure Pursuit / Potential Fields local planner, benchmarking, 60–90s demo video (physical robot + live RViz2).
