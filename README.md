# Visual-Inertial-Odometry-UAV

A lightweight, real-time Visual-Inertial Odometry (VIO) implementation that fuses monocular camera streams with IMU measurements to deliver high-frequency, drift-resistant 6-DOF state estimation for autonomous UAV systems.

---
## TEAM 


This project was developed collaboratively by and [Hazem Abusalem](https://github.com/hazem-a17) and [Abdul Karim](https://github.com/abed2k) 
under the supervision of [EMS Elektronik ve Medikal Sistemler A.Ş. (EMS)](https://www.emselektronik.com/).

---

## 📌 Table of Contents
- [Project Overview](#-project-overview)
- [System Architecture](#-system-architecture)
- [Key Features](#-key-features)
- [Hardware & Environment Requirements](#-hardware--environment-requirements)
- [Repository Structure](#-repository-structure)
- [Quick Start Guide](#-quick-start-guide)
- [Subscribed & Published Topics](#-subscribed--published-topics)
- [Performance & Drift Comparison](#-performance--drift-comparison)
- [License](#-license)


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
## 🛠️ Hardware & Environment Requirements

 | Component / Dependency | Recommended Specification |
| :--- | :--- |
| **Operating System** | Ubuntu 24.04 LTS / Debian |
| **Middleware** | ROS 2 (Jazzy / Humble) |
| **Language & Libraries** | Python 3.10+, OpenCV (`cv2`), NumPy, SciPy, `cv_bridge` |
| **Simulation Platform** | PX4 Autopilot, Gazebo Sim |

---
## 📂 Repository Structure

```text
visual-inertial-odometry-uav/
├── config/
│   └── config.py          # Camera parameters and noise settings
├── resource/
│   └── px4_vio            # ROS 2 package index marker
├── src/
│   ├── __init__.py        # Python package initialization
│   └── vio.py             # MSCKF algorithm & ROS 2 node
├── LICENSE                # MIT License
├── README.md              # Documentation
├── package.xml            # ROS 2 package manifest
└── setup.py               # Package executable setup
```

---

## 🚀 Quick Start Guide

1. Clone & Build
Navigate to your ROS 2 workspace src directory and clone the repository:
```text
cd ~/colcon_ws/src
git clone [https://github.com/hazem-a17/visual-inertial-odometry-uav.git](https://github.com/hazem-a17/visual-inertial-odometry-uav.git)
```
Install dependencies and build with colcon:
```text
cd ~/colcon_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select px4_vio
source install/setup.bash
```

2. Run the VIO Node
Launch the VIO estimation node:
```text
ros2 run px4_vio vio_node
```

---

##📡 Subscribed & Published Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/world/.../camera_left/image` | `sensor_msgs/msg/Image` | Left camera feed |
| `/world/.../camera_right/image` | `sensor_msgs/msg/Image` | Right camera feed |
| `/world/.../imu_sensor/imu` | `sensor_msgs/msg/Imu` | High-rate IMU measurement |
| `/msckf/pose` | `geometry_msgs/msg/PoseStamped` | Estimated 6-DOF UAV state output |

---
## 📊 Performance & Drift Comparison

### Frame 1: Initial State Alignment
![Frame 1 Initial State](assets/frame1.jpeg)


### Frame 2: Post-Flight Drift Divergence
![Frame 2 Post-Flight State](assets/frame2.jpeg)

---

## 📄 License
This project is licensed under the MIT License.
