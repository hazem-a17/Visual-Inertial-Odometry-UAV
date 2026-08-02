# Visual-Inertial-Odometry-UAV 🚁 Eye-in-the-Sky VIO State Estimator

A lightweight, high-frequency **Visual-Inertial Odometry (VIO)** state estimation system designed for autonomous UAVs operating in **GPS-denied environments**. Fuses stereo/monocular visual features with 6-DOF IMU acceleration and angular velocity using MSCKF (Multi-State Constraint Kalman Filter) dynamics.

---

## ⚙️ System Architecture

```text
       ┌────────────────────────┐         ┌────────────────────────┐
       │   Stereo / Mono Cam    │         │      6-DOF IMU         │
       │   (10 - 30 Hz Streams) │         │    (100 - 200 Hz)       │
       └───────────┬────────────┘         └───────────┬────────────┘
                   │                                  │
                   ▼                                  ▼
       ┌────────────────────────┐         ┌────────────────────────┐
       │ LK Optical Flow &      │         │ High-Frequency IMU     │
       │ Triangulation Update   │         │ Integration Prediction │
       └───────────┬────────────┘         └───────────┬────────────┘
                   │                                  │
                   └────────────────┬─────────────────┘
                                    │
                                    ▼
                      ┌───────────────────────────┐
                      │    MSCKF State Filter     │
                      │ 6-DOF Position & Pose Pub │
                      └─────────────┬─────────────┘
                                    │
                                    ▼
                         /msckf/pose [PoseStamped]
