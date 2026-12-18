# Mobile Navigation Robot — Dec 28 MVP Sprint Tracker

**Deadline:** December 28, 2026 | **Verdict:** `Conditional Go` (Closed-loop state estimation required — no open-loop RC toys)

## Sprint Pipeline (4 Phases)

```mermaid
flowchart TD
    HW["0. Hardware Bench<br/>Chassis, Motors+Driver, Battery, RPi<br/>RPi Cam, Ultrasonic, MPU6050/Encoders"] --> P1A

    subgraph P1["Phase 1: Foundation & Kinematics"]
        P1A["1.1 RPi OS + ROS 2 + Laptop SSH/RViz2"] --> P1B["1.2 Diff-Drive Kinematics + /cmd_vel Motor Node"]
        P1B --> P1C["1.3 Minimal URDF + TF2 (base_link, sensors)"]
    end

    P1C --> P2A

    subgraph P2["Phase 2: Closed-Loop State & Control"]
        P2A["2.1 MPU6050 IMU / Encoder Driver Node"] --> P2B["2.2 Odometry (nav_msgs/Odometry) + odom->base_link TF2"]
        P2B --> P2C["2.3 PID Heading & Velocity Controller"]
        P2C --> P2D["2.4 RViz2 Live Path / Trail Verification"]
    end

    P2D --> P3A

    subgraph P3["Phase 3: Perception & Safety FSM"]
        P3A["3.1 RPi Camera Calibration (YAML)"] --> P3B["3.2 OpenCV / AprilTag Target Detection"]
        P3B --> P3C["3.3 Ultrasonic Range Node + Safety Override"]
        P3C --> P3D["3.4 Navigation FSM: SEARCH -> APPROACH -> AVOID -> STOP"]
    end

    P3D --> P4A

    subgraph P4["Phase 4: Planning & Ship"]
        P4A["4.1 Local Planner (Pure Pursuit / Potential Fields)"] --> P4B["4.2 Field Benchmarking & Tuning"]
        P4B --> P4C["4.3 60-90s Demo Video (Robot + Live RViz2)"]
        P4C --> P4D["4.4 Clean GitHub Repo + Architecture README"]
    end
```

---

## Tick-Off Checklist

### 0. Hardware Readiness
- [ ] Chassis assembled with 2x/4x DC motors + wheels + caster
- [ ] Motor driver (e.g., L298N / TB6612FNG) wired to RPi GPIO + external battery/power
- [ ] Separate/regulated 5V power for Raspberry Pi (no brownouts under motor load)
- [ ] **MPU6050 IMU** (I2C) and/or **wheel encoders** mounted & wired
- [ ] **RPi Camera** connected & tested
- [ ] **Ultrasonic sensor** (HC-SR04 with voltage divider on Echo) mounted & wired

### Phase 1 — ROS 2 Architecture, Kinematics & `/cmd_vel`
- [ ] Ubuntu + ROS 2 installed on RPi; laptop on same network (`ROS_DOMAIN_ID` matched)
- [ ] ROS 2 workspace & package created in `robotics_mobile_navigation`
- [ ] Differential-drive kinematics equations implemented ($v, \omega \rightarrow v_L, v_R \rightarrow \text{PWM}$)
- [ ] `/cmd_vel` (`geometry_msgs/Twist`) motor driver node tested with `teleop_twist_keyboard`
- [ ] Minimal URDF + `robot_state_publisher` + static `TF2` transforms visible in RViz2

### Phase 2 — Odometry, IMU & Closed-Loop PID
- [ ] MPU6050 IMU node publishing `sensor_msgs/Imu` (and/or encoder ticks node)
- [ ] Complementary filter / odometry integrator publishing `nav_msgs/Odometry` + `odom -> base_link` `TF2`
- [ ] Closed-loop PID controller for heading ($\theta$) and linear velocity ($v$)
- [ ] Robot drives a repeatable 1m line & 90° turn with live trail in RViz2

### Phase 3 — Vision, Ultrasonic & Safety FSM
- [ ] RPi Camera calibrated (checkerboard → `camera_info` YAML)
- [ ] OpenCV / AprilTag detector publishing target bearing & distance/area
- [ ] Ultrasonic node publishing `sensor_msgs/Range` with hard safety stop override
- [ ] FSM implemented & tested: `SEARCH` → `APPROACH` → `AVOID` → `STOP`

### Phase 4 — Local Planning, Benchmarking & Ship (By Dec 28)
- [ ] Local planner (Pure Pursuit or Potential Fields) integrated
- [ ] Benchmark runs logged (success rate, stopping distance, heading error)
- [ ] 60–90s demo video recorded (physical robot + live RViz2 side-by-side)
- [ ] Clean GitHub repo + architecture README pushed
