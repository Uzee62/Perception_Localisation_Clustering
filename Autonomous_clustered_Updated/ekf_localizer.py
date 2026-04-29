"""
ekf_localizer.py — Extended Kalman Filter localizer (Layer 01).

Fuses noisy GPS fixes and IMU yaw readings into a smooth pose estimate.
State vector: [x (East metres), y (North metres), yaw (degrees)]

GPS arrives at ~5 Hz; IMU at frame rate.
Call predict() every frame, update() only when a GPS fix arrives.

Unchanged from v1.
"""

import math
import numpy as np
from datatypes import GPSFix, IMUReading, Pose


class EKFLocalizer:

    ORIGIN_LAT    = 34.0
    ORIGIN_LON    = 76.0
    DEG_PER_METRE = 1.0 / 111_111

    def __init__(self):
        self.x   = 0.0
        self.y   = 0.0
        self.yaw = 0.0
        self.P   = np.eye(3) * 2.0
        self.Q   = np.diag([0.05, 0.05, 0.01])
        self.R_gps = np.diag([2.5, 2.5])

    def predict(self, imu: IMUReading, dt: float, speed: float) -> None:
        """Motion model: constant speed, heading from IMU yaw."""
        rad       = math.radians(self.yaw)
        self.x   += speed * math.cos(rad) * dt
        self.y   += speed * math.sin(rad) * dt
        self.yaw  = imu.yaw
        F         = np.eye(3)
        self.P    = F @ self.P @ F.T + self.Q

    def update(self, gps: GPSFix) -> None:
        """Measurement update with one GPS fix."""
        mx = ((gps.lon - self.ORIGIN_LON)
              / (self.DEG_PER_METRE * math.cos(math.radians(self.ORIGIN_LAT))))
        my = (gps.lat - self.ORIGIN_LAT) / self.DEG_PER_METRE
        innov = np.array([mx - self.x, my - self.y])
        H     = np.array([[1,0,0],[0,1,0]])
        S     = H @ self.P @ H.T + self.R_gps
        K     = self.P @ H.T @ np.linalg.inv(S)
        delta = K @ innov
        self.x   += delta[0]
        self.y   += delta[1]
        self.yaw += delta[2]
        self.P    = (np.eye(3) - K @ H) @ self.P

    def pose(self) -> Pose:
        return Pose(x=self.x, y=self.y, yaw=self.yaw, cov=float(self.P[0,0]))
