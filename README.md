# Visual-Inertial-Odometry-UAV

A lightweight, real-time Visual-Inertial Odometry (VIO) implementation that fuses monocular camera streams with IMU measurements to deliver high-frequency, drift-resistant 6-DOF state estimation for autonomous UAV systems.

---

##  Project Overview

This repository implements autonomous aerial state estimation by fusing high-rate IMU angular velocity and acceleration with visual feature tracking. The system enables real-time 6-DOF pose estimation for UAVs operating in GPS-denied environments.

### Key Features
* **High-Frequency State Estimation:** IMU prediction loop running at high sampling rates.
* **Feature Tracking & Drift Correction:** Robust feature detection and optical flow tracking to constrain position and orientation drift.
* **ROS 2 & PX4 Integration:** Seamless bridge via MAVROS and ROS 2 middleware.

---

## ⚙️ System Architecture
```text
┌────────────────────────┐         ┌────────────────────────┐
│   Camera Sensor Stream │         │ 6-DOF IMU Measurements │
└───────────┬────────────┘         └───────────┬────────────┘
            │                                  │
            ▼                                  ▼
┌────────────────────────┐         ┌────────────────────────┐
│   Feature Detection    │         │     High-Frequency     │
│     & Optical Flow     │         │    State Prediction    │
└───────────┬────────────┘         └───────────┬────────────┘
            │                                  │
            └────────────────┬─────────────────┘
                             │
                             ▼
              ┌─────────────────────────────┐
              │ Extended Kalman Filter /    │
              │         MSCKF Node          │
              └──────────────┬──────────────┘
                             │
                             ▼
                 Published 6-DOF Pose

```
---
## ✨ Key Features

⚡ High-Frequency State Estimation: IMU prediction loop running at high sampling rates to propagate body orientation and velocity.

👁️ Feature Tracking & Drift Correction: Robust feature detection (Lucas-Kanade optical flow) and stereo triangulation to constrain spatial drift.

🛡️ Outlier Rejection: Innovation thresholding and robust filtering to discard faulty visual tracks.

🤖 ROS 2 & PX4 Integration: Seamless bridge via MAVROS, ROS 2 middleware, and Gazebo simulation topics.
---

