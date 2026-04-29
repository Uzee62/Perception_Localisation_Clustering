"""
sensor_sim.py — Simulated GPS, IMU and LiDAR sensor layer (Layer 00).

Produces noisy GPS/IMU readings and a simulated LiDAR point cloud.
In production replace with real serial / ROS drivers — nothing else changes.

v2: added lidar() method returning List[LidarPoint]
"""

import math
import random
from typing import List

from datatypes import GPSFix, IMUReading, LidarPoint, Pose


class SensorSimulator:
    """
    Simulates three sensors around a known ground-truth pose:

      gps()   → GPSFix        noisy lat/lon at ~5 Hz
      imu()   → IMUReading    noisy yaw/pitch/roll every frame
      lidar() → List[LidarPoint]  360° point cloud every frame

    Call update_truth() each frame with the latest EKF pose.
    """

    ORIGIN_LAT    = 34.0          # Dal Lake area, Kashmir
    ORIGIN_LON    = 76.0
    DEG_PER_METRE = 1.0 / 111_111

    # GPS noise
    GPS_NOISE_M  = 1.5
    GPS_HDOP_MIN = 0.8
    GPS_HDOP_MAX = 2.0

    # IMU noise
    IMU_YAW_STD   = 0.5    # degrees
    IMU_PITCH_STD = 0.3
    IMU_ROLL_STD  = 1.0
    IMU_ACC_STD   = 0.05   # m/s²

    # LiDAR simulation
    LIDAR_RAYS        = 360        # one ray per degree
    LIDAR_MAX_RANGE   = 30.0       # metres
    LIDAR_NOISE       = 0.05       # metres std dev
    LIDAR_OBSTACLE_R  = 8.0        # simulated obstacle ring radius
    OBSTACLE_ARC_DEG  = 40         # arc width of simulated obstacle

    def __init__(self, obstacle_bearing_deg: float = 45.0):
        """
        Parameters
        ----------
        obstacle_bearing_deg : direction of the simulated static obstacle
                               relative to vessel forward (degrees).
                               Change this to test different obstacle layouts.
        """
        self._true_x   = 0.0
        self._true_y   = 0.0
        self._true_yaw = 0.0
        self._obstacle_bearing = obstacle_bearing_deg

    # ── public API ────────────────────────────────────────────────────────────

    def update_truth(self, pose: Pose) -> None:
        """Sync ground-truth position from EKF output each frame."""
        self._true_x   = pose.x
        self._true_y   = pose.y
        self._true_yaw = pose.yaw

    def gps(self) -> GPSFix:
        """Noisy GPS fix in lat/lon."""
        nx  = self._true_x + random.gauss(0, self.GPS_NOISE_M)
        ny  = self._true_y + random.gauss(0, self.GPS_NOISE_M)
        lat = self.ORIGIN_LAT + ny * self.DEG_PER_METRE
        lon = (self.ORIGIN_LON
               + nx * self.DEG_PER_METRE
               * math.cos(math.radians(self.ORIGIN_LAT)))
        return GPSFix(
            lat=lat,
            lon=lon,
            hdop=round(random.uniform(self.GPS_HDOP_MIN, self.GPS_HDOP_MAX), 2)
        )

    def imu(self) -> IMUReading:
        """Noisy IMU reading."""
        return IMUReading(
            yaw=  self._true_yaw + random.gauss(0, self.IMU_YAW_STD),
            pitch=random.gauss(0, self.IMU_PITCH_STD),
            roll= random.gauss(0, self.IMU_ROLL_STD),
            ax=   random.gauss(0, self.IMU_ACC_STD),
            ay=   random.gauss(0, self.IMU_ACC_STD),
        )

    def lidar(self) -> List[LidarPoint]:
        """
        Simulated 360° LiDAR sweep.

        Returns LIDAR_RAYS points, one per degree.
        Most rays return max range (open water).
        Rays in the obstacle arc return LIDAR_OBSTACLE_R with height 0.6m.

        All ranges are in vessel body frame (theta=0 = vessel forward).
        """
        points: List[LidarPoint] = []
        half_arc = self.OBSTACLE_ARC_DEG / 2

        for deg in range(self.LIDAR_RAYS):
            theta = float(deg)   # body-frame degrees

            # check if this ray hits the simulated obstacle arc
            angle_diff = abs(((theta - self._obstacle_bearing) + 180) % 360 - 180)

            if angle_diff <= half_arc:
                # obstacle hit
                r = self.LIDAR_OBSTACLE_R + random.gauss(0, self.LIDAR_NOISE)
                r = max(0.5, r)
                points.append(LidarPoint(r=r, theta=theta, z=0.6))
            else:
                # open water — return max range with small noise
                r = self.LIDAR_MAX_RANGE + random.gauss(0, self.LIDAR_NOISE * 2)
                r = min(self.LIDAR_MAX_RANGE, max(1.0, r))
                points.append(LidarPoint(r=r, theta=theta, z=0.0))

        return points
