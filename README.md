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
✨ Key Features⚡ High-Frequency Prediction: Propagates body orientation, velocity, and position via high-rate IMU integration.👁️ Feature Tracking & Triangulation: Uses Lucas-Kanade optical flow and OpenCV feature detection to constrain spatial drift.🛡️ Outlier Rejection: Implements Mahalanobis distance gating and innovations thresholding to filter out bad feature tracks.🤖 ROS 2 & PX4 Ready: Native support for Gazebo simulation, ROS 2 Jazzy, MAVROS, and PX4 Autopilot topic interfaces.🛠️ Hardware & Environment RequirementsComponent / DependencyRecommended SpecificationOperating SystemUbuntu 24.04 LTS / Debian BookwormMiddlewareROS 2 (Jazzy / Humble)Language & LibrariesPython 3.10+, NumPy, OpenCV (cv2), SciPy, cv_bridgeSimulation / PlatformPX4 Autopilot, Gazebo Sim, or physical Quadrotor📂 Repository StructurePlaintextvisual-inertial-odometry-uav/
├── config/
│   └── config.py          # Intrinsic parameters and filter noise settings
├── resource/
│   └── px4_vio            # ROS 2 package index marker
├── src/
│   ├── __init__.py        # Python package initialization
│   └── vio.py             # MSCKF algorithm, optical flow tracking, & ROS 2 node
├── LICENSE                # MIT License
├── README.md              # Documentation
├── package.xml            # ROS 2 package manifest
└── setup.py               # Package executable setup
🚀 Quick Start Guide1. Clone & BuildNavigate to your ROS 2 workspace src directory and clone the repository:Bashcd ~/colcon_ws/src
git clone [https://github.com/hazem-a17/visual-inertial-odometry-uav.git](https://github.com/hazem-a17/visual-inertial-odometry-uav.git)
Install dependencies and build with colcon:Bashcd ~/colcon_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select px4_vio
source install/setup.bash
2. Run the VIO NodeLaunch the VIO estimation node:Bashros2 run px4_vio vio_node
📡 Subscribed & Published TopicsTopicTypeDescription/world/.../camera_left/imagesensor_msgs/msg/ImageLeft stereo camera feed/world/.../camera_right/imagesensor_msgs/msg/ImageRight stereo camera feed/world/.../imu_sensor/imusensor_msgs/msg/ImuHigh-rate IMU angular velocity & linear acceleration/msckf/posegeometry_msgs/msg/PoseStampedEstimated 6-DOF UAV state output📄 LicenseThis project is licensed under the MIT License.
