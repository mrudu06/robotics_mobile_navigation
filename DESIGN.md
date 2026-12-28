# System Design — Closed-Loop Mobile Navigation Robot

## 1. Design Goals & Constraints
- **Closed-Loop Control:** No open-loop timed motor commands. Heading ($\theta$) and yaw rate ($\omega_z$) are closed using the **MPU6050 IMU** (and/or wheel encoders), with PID feedback driving left/right motor PWM.
- **Compute Split:**
  - **ESP32 (onboard):** Runs real-time L298N hardware PWM, MPU6050 I2C, HC-SR04 ultrasonic, and 500 ms watchdog safety stop, streaming 50 Hz telemetry over 2.4 GHz Wi-Fi UDP.
  - **Laptop WSL2 (`Ubuntu 22.04` + ROS 2 Humble):** Runs `/cmd_vel` UDP bridge, odometry/PID control, OpenCV/AprilTag vision, safety FSM, and **RViz2** visualization.

---

## 2. Hardware & GPIO Pinout (ESP32 DevKit)

| Component | Module Pin | ESP32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **MPU6050 IMU** | `VCC` / `GND` | `3V3` / `GND` | I2C bus |
| | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` | |
| **Ultrasonic (HC-SR04)** | `VCC` / `GND` | `VIN (5V)` / `GND` | |
| | `TRIG` | `GPIO 18` | |
| | `ECHO` | `GPIO 19` | **1kΩ / 2kΩ voltage divider (5V → 3.3V)** |
| **L298N Motor Driver** | `ENA` (Left PWM) | `GPIO 25` | Hardware LEDC PWM (jumper removed) |
| | `IN1` / `IN2` | `GPIO 26` / `GPIO 27` | Left motor direction |
| | `ENB` (Right PWM) | `GPIO 32` | Hardware LEDC PWM (jumper removed) |
| | `IN3` / `IN4` | `GPIO 33` / `GPIO 14` | Right motor direction |
| | `GND` | `GND` | Common ground with battery & ESP32 |
| **Vision Camera** | Phone IP Cam | Wi-Fi MJPEG/RTSP | Intrinsic calibration via checkerboard YAML |

---

## 3. Differential-Drive Kinematics & Control
Given desired chassis linear velocity $v$ (`linear.x`) and angular velocity $\omega$ (`angular.z`) with wheel track width $L$:

$$v_L = v - \frac{\omega L}{2}, \qquad v_R = v + \frac{\omega L}{2}$$

- **Closed-Loop PID:**
  - Heading PID computes corrective angular velocity $\omega_{\text{cmd}}$ from $(\theta_{\text{target}} - \theta_{\text{IMU}})$ and gyro rate $\omega_z$.
  - Motor driver maps $(v_L, v_R)$ to calibrated PWM duty cycles and H-bridge direction pins.

---

## 4. Planned ROS 2 Architecture

### Nodes & Topics
- `motor_driver_node`: Subscribes to `/cmd_vel` (`geometry_msgs/Twist`), drives L298N via `GPIO 12/5/6` & `13/20/21`.
- `imu_node`: Reads MPU6050 over I2C, publishes `/imu/data` (`sensor_msgs/Imu`).
- `odom_node`: Fuses IMU heading + calibrated linear velocity, publishes `/odom` (`nav_msgs/Odometry`) and broadcasts `odom → base_link` `TF2`.
- `ultrasonic_node`: Reads HC-SR04, publishes `/ultrasonic/range` (`sensor_msgs/Range`).
- `vision_node`: Captures RPi Camera frames, publishes calibrated `camera_info` and target bearing/distance (`/target_pose`).
- `nav_fsm_node`: Executes `SEARCH → APPROACH → AVOID → STOP` state machine + local planner, publishing `/cmd_vel`.

### TF2 Transform Tree
```text
odom
 └── base_link
      ├── imu_link
      ├── camera_link
      └── ultrasonic_link
```

---

## 5. Safety & Navigation FSM
- **`SEARCH`:** Rotate slowly in place until target (AprilTag / color marker) is acquired.
- **`APPROACH`:** Track target bearing/distance via visual servoing + local planner.
- **`AVOID`:** Triggered when `/ultrasonic/range` drops below safety threshold; overrides `/cmd_vel` to stop/clear obstacle.
- **`STOP`:** Target reached within tolerance or emergency stop triggered.
