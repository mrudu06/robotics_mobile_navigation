# System Design — Closed-Loop Mobile Navigation Robot

## 1. Design Goals & Constraints
- **Closed-Loop Control:** No open-loop timed motor commands. Heading ($\theta$) and yaw rate ($\omega_z$) are closed using the **MPU6050 IMU** (and/or wheel encoders), with PID feedback driving left/right motor PWM.
- **Compute Split:**
  - **Raspberry Pi (onboard):** Runs all hardware drivers, state estimation, vision/ultrasonic nodes, and closed-loop PID control headlessly on Ubuntu Server + ROS 2.
  - **Laptop (offboard):** Runs **RViz2** and `teleop_twist_keyboard` over the same `ROS_DOMAIN_ID` (avoids heavy 3D Gazebo simulation overhead on integrated graphics).

---

## 2. Hardware & GPIO Pinout (RPi 40-Pin BCM)

| Component | Module Pin | RPi BCM | Physical Pin | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **MPU6050 IMU** | `VCC` / `GND` | `3.3V` / `GND` | Pin 1 / Pin 9 | I2C1 bus |
| | `SDA` / `SCL` | `GPIO 2` / `GPIO 3` | Pin 3 / Pin 5 | |
| **Ultrasonic (HC-SR04)** | `VCC` / `GND` | `5V` / `GND` | Pin 2 / Pin 6 | |
| | `TRIG` | `GPIO 23` | Pin 16 | Direct 3.3V trigger |
| | `ECHO` | `GPIO 24` | Pin 18 | **1kΩ / 2kΩ voltage divider (5V → 3.3V)** |
| **L298N Motor Driver** | `ENA` (Left PWM) | `GPIO 12` | Pin 32 | Hardware PWM0 (jumper removed) |
| | `IN1` / `IN2` | `GPIO 5` / `GPIO 6` | Pin 29 / Pin 31 | Left motor direction |
| | `ENB` (Right PWM) | `GPIO 13` | Pin 33 | Hardware PWM1 (jumper removed) |
| | `IN3` / `IN4` | `GPIO 20` / `GPIO 21` | Pin 38 / Pin 40 | Right motor direction |
| | `GND` | `GND` | Pin 39 | Common ground with battery & RPi |
| **RPi Camera** | CSI Ribbon | `CAM0` / `CSI` | Ribbon Port | Intrinsic calibration via checkerboard YAML |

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
