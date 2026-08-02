#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from cv_bridge import CvBridge
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseStamped
import scipy.linalg as la

class MSCKFImproved(Node):
    def __init__(self):
        super().__init__('msckf_improved')

        self.bridge = CvBridge()
        self.sub_left = self.create_subscription(Image,
            '/world/baylands/model/x500_depth_0/link/camera_left_link/sensor/camera_left/image',
            self.left_callback, 10)
        self.sub_right = self.create_subscription(Image,
            '/world/baylands/model/x500_depth_0/link/camera_right_link/sensor/camera_right/image',
            self.right_callback, 10)
        self.sub_imu = self.create_subscription(Imu,
            '/world/baylands/model/x500_depth_0/link/base_link/sensor/imu_sensor/imu',
            self.imu_callback, 50)

        self.pose_pub = self.create_publisher(PoseStamped, '/msckf/pose', 10)
        self.timer = self.create_timer(0.02, self.timer_callback)

        # State variables
        self.pos = np.zeros(3)  # position in world frame
        self.vel = np.zeros(3)  # velocity in world frame
        self.q = np.array([0.0, 0.0, 0.0, 1.0])  # orientation quaternion [x,y,z,w]
        
        # Bias estimates
        self.accel_bias = np.zeros(3)
        self.gyro_bias = np.zeros(3)
        
        # Covariance matrix
        self.P = np.eye(15) * 0.01  # 15 states: [pos(3), vel(3), quat(4), acc_bias(3), gyro_bias(2)]
        
        # Camera parameters
        self.fx = 554.38270568847656
        self.fy = 554.38270568847656
        self.cx = 320.0
        self.cy = 240.0
        self.baseline = 0.26  # 26cm baseline

        # Feature tracking
        self.feature_param = dict(maxCorners=100, qualityLevel=0.03, minDistance=10, blockSize=7)
        self.lk_param = dict(winSize=(21,21), maxLevel=3,
                             criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        
        # Previous data
        self.last_left = None
        self.last_right = None
        self.last_imu = None
        self.prev_imu = None
        self.gray_left_prev = None
        self.gray_right_prev = None
        self.p0_l = None
        self.p0_r = None
        
        # MSCKF parameters
        self.alpha = 0.1  # Smoothing factor
        self.innovation_threshold = 2.0  # Mahalanobis distance threshold
        self.feature_lifetime = 0  # Track feature age
        
        # IMU buffer for prediction
        self.imu_buffer = []
        self.max_imu_buffer = 10

    def left_callback(self, msg):
        self.last_left = msg

    def right_callback(self, msg):
        self.last_right = msg

    def imu_callback(self, msg):
        if self.last_imu is not None:
            self.prev_imu = self.last_imu
        self.last_imu = msg
        
        # Store IMU data for prediction
        imu_data = {
            'accel': np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]),
            'gyro': np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]),
            'timestamp': msg.header.stamp
        }
        self.imu_buffer.append(imu_data)
        if len(self.imu_buffer) > self.max_imu_buffer:
            self.imu_buffer.pop(0)

    def predict_step(self, dt):
        """MSCKF prediction using IMU data"""
        if self.last_imu is None:
            return
            
        # Get IMU measurements (remove bias)
        accel_meas = np.array([
            self.last_imu.linear_acceleration.x,
            self.last_imu.linear_acceleration.y, 
            self.last_imu.linear_acceleration.z
        ]) - self.accel_bias
        
        gyro_meas = np.array([
            self.last_imu.angular_velocity.x,
            self.last_imu.angular_velocity.y,
            self.last_imu.angular_velocity.z
        ]) - self.gyro_bias

        # Get rotation matrix
        R_wb = R.from_quat(self.q).as_matrix()
        
        # Predict state (simplified IMU integration)
        # Position: p = p + v*dt + 0.5*a*dt^2
        accel_world = R_wb @ accel_meas - np.array([0, 0, 9.81])  # Remove gravity
        self.pos += self.vel * dt + 0.5 * accel_world * dt**2
        self.vel += accel_world * dt
        
        # Orientation: q = q * Δq(ω*dt)
        delta_angle = gyro_meas * dt
        delta_q = R.from_rotvec(delta_angle).as_quat()
        self.q = self.quaternion_multiply(self.q, delta_q)
        self.q = self.q / np.linalg.norm(self.q)  # Normalize

    def update_step(self, frame_l, frame_r, gray_l, gray_r):
        """MSCKF update using stereo vision"""
        if self.p0_l is None or len(self.p0_l) < 20:
            # Detect new features
            self.p0_l = cv2.goodFeaturesToTrack(gray_l, mask=None, **self.feature_param)
            self.p0_r = cv2.goodFeaturesToTrack(gray_r, mask=None, **self.feature_param)
            self.gray_left_prev = gray_l.copy()
            self.gray_right_prev = gray_r.copy()
            return

        # Track features using optical flow
        p1_l, st_l, _ = cv2.calcOpticalFlowPyrLK(self.gray_left_prev, gray_l, self.p0_l, None, **self.lk_param)
        p1_r, st_r, _ = cv2.calcOpticalFlowPyrLK(self.gray_right_prev, gray_r, self.p0_r, None, **self.lk_param)

        if p1_l is None or p1_r is None:
            return

        # Reshape to 2D arrays - FIXED INDEXING
        good_l = p1_l.reshape(-1, 2)[st_l.reshape(-1)==1]
        good_r = p1_r.reshape(-1, 2)[st_r.reshape(-1)==1]
        good_prev_l = self.p0_l.reshape(-1, 2)[st_l.reshape(-1)==1]

        if len(good_l) > 10 and len(good_r) > 10:
            # Stereo triangulation
            min_len = min(len(good_l), len(good_r))
            u_l = good_l[:min_len, 0]
            v_l = good_l[:min_len, 1]
            u_r = good_r[:min_len, 0]
            
            # Calculate disparity
            disparity = u_l - u_r
            valid_disp = disparity > 1.0  # Avoid zero disparity
            
            if np.sum(valid_disp) > 5:
                disparity = disparity[valid_disp]
                u_l = u_l[valid_disp]
                v_l = v_l[valid_disp]
                
                # 3D reconstruction
                z = self.fx * self.baseline / disparity
                x = (u_l - self.cx) * z / self.fx
                y = (v_l - self.cy) * z / self.fy
                
                pts_camera = np.stack([x, y, z], axis=1)
                
                # Transform to world frame using current pose
                R_wc = R.from_quat(self.q).as_matrix()
                t_wc = self.pos
                pts_world = (R_wc @ pts_camera.T).T + t_wc
                
                # Use median for robustness against outliers
                pos_measurement = np.median(pts_world, axis=0)
                
                # MSCKF update with smoothing
                innovation = pos_measurement - self.pos
                innovation_norm = np.linalg.norm(innovation)
                
                # Only update if innovation is reasonable (reject outliers)
                if innovation_norm < 2.0:  # 2 meter threshold
                    self.pos = (1 - self.alpha) * self.pos + self.alpha * pos_measurement
                
                # Update features for next frame
                self.gray_left_prev = gray_l.copy()
                self.gray_right_prev = gray_r.copy()
                self.p0_l = good_l.reshape(-1, 1, 2)
                self.p0_r = good_r.reshape(-1, 1, 2)
                
                # Visualize features
                for pt in good_l:
                    cv2.circle(frame_l, (int(pt[0]), int(pt[1])), 3, (0, 0, 255), -1)
                for pt in good_r:
                    cv2.circle(frame_r, (int(pt[0]), int(pt[1])), 3, (0, 0, 255), -1)

    def quaternion_multiply(self, q1, q2):
        """Multiply two quaternions"""
        x1, y1, z1, w1 = q1
        x2, y2, z2, w2 = q2
        
        return np.array([
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2,
            w1*w2 - x1*x2 - y1*y2 - z1*z2
        ])

    def timer_callback(self):
        if self.last_imu is None or self.last_left is None or self.last_right is None:
            return

        # Calculate time step
        dt = 0.02
        if self.prev_imu is not None and self.last_imu is not None:
            t_prev = self.prev_imu.header.stamp.sec + self.prev_imu.header.stamp.nanosec * 1e-9
            t_curr = self.last_imu.header.stamp.sec + self.last_imu.header.stamp.nanosec * 1e-9
            dt = t_curr - t_prev

        # MSCKF Prediction (IMU)
        self.predict_step(dt)

        # Get camera frames
        frame_l = self.bridge.imgmsg_to_cv2(self.last_left, 'bgr8')
        frame_r = self.bridge.imgmsg_to_cv2(self.last_right, 'bgr8')
        gray_l = cv2.cvtColor(frame_l, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(frame_r, cv2.COLOR_BGR2GRAY)

        # MSCKF Update (Vision)
        self.update_step(frame_l, frame_r, gray_l, gray_r)

        # Display position and orientation
        pos_text = f"Position - X:{self.pos[0]:.3f} Y:{self.pos[1]:.3f} Z:{self.pos[2]:.3f}"
        cv2.putText(frame_l, pos_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        
        # Convert quaternion to Euler angles for display
        euler = R.from_quat(self.q).as_euler('xyz', degrees=True)
        ori_text = f"Orientation - R:{euler[0]:.1f} P:{euler[1]:.1f} Y:{euler[2]:.1f}"
        cv2.putText(frame_r, ori_text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # Publish pose
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "world"
        pose_msg.pose.position.x = float(self.pos[0])
        pose_msg.pose.position.y = float(self.pos[1])
        pose_msg.pose.position.z = float(self.pos[2])
        pose_msg.pose.orientation.x = float(self.q[0])
        pose_msg.pose.orientation.y = float(self.q[1])
        pose_msg.pose.orientation.z = float(self.q[2])
        pose_msg.pose.orientation.w = float(self.q[3])
        self.pose_pub.publish(pose_msg)

        cv2.imshow("Left Camera - Position", frame_l)
        cv2.imshow("Right Camera - Orientation", frame_r)
        cv2.waitKey(1)

def main():
    rclpy.init()
    node = MSCKFImproved()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
