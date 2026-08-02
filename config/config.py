import numpy as np

# Camera Intrinsic Parameters
CAMERA_MATRIX = np.array([
    [458.654, 0.0, 367.215],
    [0.0, 457.296, 248.375],
    [0.0, 0.0, 1.0]
], dtype=np.float64)

DISTORTION_COEFFS = np.array([-0.283408, 0.073959, 0.000193, 0.001761], dtype=np.float64)

# VIO / Filter Noise Configurations
GYRO_NOISE_DENSITY = 1.6968e-04
ACCEL_NOISE_DENSITY = 2.0000e-03
GYRO_RANDOM_WALK = 1.9393e-05
ACCEL_RANDOM_WALK = 3.0000e-03

# Tracker Settings
MAX_FEATURE_COUNT = 150
MIN_FEATURE_DISTANCE = 10
