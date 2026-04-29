"""
ipm_localizer.py — Camera-to-world localizer using proper CameraModel.

Ported from test_final.py which already works correctly.
Uses rotation matrix + ray-plane intersection on Z=0 water surface.

Coordinate frames
─────────────────
World / Nadir frame:
    X = right of vessel
    Y = forward (away from camera)
    Z = up
    Origin = nadir (water point directly below camera)

ENU frame:
    X = East,  Y = North
    Origin = vessel start position

Pipeline:
    BoundingBox (pixels)
        → bottom-centre pixel (water contact point)
        → CameraModel.pixel_to_world()  → (wx, wy) nadir-relative metres
        → rotate by vessel yaw + add vessel ENU position
        → DebrisPosition (ENU metres + real distance)

Camera parameters — edit to match your vessel mount:
    CAM_HEIGHT_M = 2.5    metres above water
    CAM_TILT_DEG = 25.0   degrees downward from horizontal
    CAM_HFOV_DEG = 70.0   horizontal field of view
"""

import math
from typing import List, Optional, Tuple

import numpy as np

from datatypes import BoundingBox, DebrisPosition, Pose


# ─────────────────────────────────────────────────────────────────────────────
# DEFAULT CAMERA PARAMETERS  — edit these
# ─────────────────────────────────────────────────────────────────────────────
CAM_HEIGHT_M = 2.5
CAM_TILT_DEG = 25.0
CAM_HFOV_DEG = 70.0


# ─────────────────────────────────────────────────────────────────────────────
# CAMERA MODEL  (direct port from test_final.py)
# ─────────────────────────────────────────────────────────────────────────────

class CameraModel:
    """
    Analytical pinhole camera model for a downward-tilted camera.
    No lens distortion.

    Rotation matrix (world → camera):
        Row 0 = cam_X = [1,   0,     0   ]
        Row 1 = cam_Y = [0,  -sin,  -cos ]   (Y down in image)
        Row 2 = cam_Z = [0,   cos,  -sin ]   (optical axis)
    """

    MAX_DIST_M = 50.0

    def __init__(self,
                 frame_width:  int,
                 frame_height: int,
                 height_m:     float = CAM_HEIGHT_M,
                 tilt_deg:     float = CAM_TILT_DEG,
                 hfov_deg:     float = CAM_HFOV_DEG):

        self.W        = frame_width
        self.H        = frame_height
        self.height_m = height_m

        # intrinsics
        self.fx = (frame_width  / 2.0) / math.tan(math.radians(hfov_deg / 2.0))
        self.fy = self.fx
        self.cx = frame_width  / 2.0
        self.cy = frame_height / 2.0

        self.K     = np.array([[self.fx, 0, self.cx],
                                [0, self.fy, self.cy],
                                [0, 0,       1      ]], dtype=np.float64)
        self.K_inv = np.linalg.inv(self.K)

        # rotation world → camera
        t  = math.radians(tilt_deg)
        ct = math.cos(t)
        st = math.sin(t)
        self.R = np.array([[1,  0,    0  ],
                            [0, -st,  -ct ],
                            [0,  ct,  -st ]], dtype=np.float64)

        # camera centre in world (nadir = origin, camera is at height_m above)
        self.C_world = np.array([0.0, 0.0, height_m], dtype=np.float64)

        # horizon pixel row: v_h = cy - fy*tan(tilt)
        self.v_horizon = (self.cy - self.fy * (st / ct)) if ct > 1e-9 else -9999.0

        print(f"[CAM] height={height_m}m  tilt={tilt_deg}deg  hfov={hfov_deg}deg")
        print(f"[CAM] horizon_row={self.v_horizon:.0f}px  "
              f"(pixels BELOW this row project to water)")

    def pixel_to_world(self, u: float, v: float
                       ) -> Optional[Tuple[float, float]]:
        """
        Back-project pixel (u, v) onto Z=0 water plane.

        Returns (X, Y) metres in nadir frame or None if above horizon.
            X = lateral  (+ = right)
            Y = forward  (+ = ahead of vessel)
        """
        ray_cam   = self.K_inv @ np.array([u, v, 1.0], dtype=np.float64)
        ray_world = self.R.T   @ ray_cam          # camera → world

        if ray_world[2] >= -1e-9:                 # ray not pointing down
            return None

        s        = -self.C_world[2] / ray_world[2]
        world_pt = self.C_world + s * ray_world

        dist = math.hypot(float(world_pt[0]), float(world_pt[1]))
        if dist > self.MAX_DIST_M:
            return None

        return float(world_pt[0]), float(world_pt[1])

    def distance_m(self, u: float, v: float) -> Optional[float]:
        """Horizontal distance in metres from nadir to the floor point."""
        wp = self.pixel_to_world(u, v)
        return math.hypot(wp[0], wp[1]) if wp is not None else None


# ─────────────────────────────────────────────────────────────────────────────
# IPM LOCALIZER
# ─────────────────────────────────────────────────────────────────────────────

class IPMDebrisLocalizer:
    """
    Converts YOLO BoundingBoxes → ENU DebrisPositions with real distances.

    For each detection:
      1. Bottom-centre pixel  →  CameraModel.pixel_to_world()
         → nadir-relative (wx=lateral, wy=forward) in metres
      2. Rotate by vessel heading, translate by vessel ENU position
         → global ENU (x, y) in metres
      3. Distance = hypot(wx, wy) — real metres from vessel to debris
    """

    def __init__(self,
                 img_w:        int   = 1280,
                 img_h:        int   = 720,
                 height_m:     float = CAM_HEIGHT_M,
                 tilt_deg:     float = CAM_TILT_DEG,
                 hfov_deg:     float = CAM_HFOV_DEG):

        self.cam   = CameraModel(img_w, img_h, height_m, tilt_deg, hfov_deg)
        self.img_h = img_h

    def project(self,
                boxes: List[BoundingBox],
                pose:  Pose) -> List[DebrisPosition]:
        """
        Project YOLO boxes to ENU positions.

        Parameters
        ----------
        boxes : YOLO detections (pixel coords)
        pose  : current EKF vessel pose

        Returns
        -------
        List[DebrisPosition] — each with real ENU position and distance.
        Boxes above the horizon are silently skipped.
        """
        results: List[DebrisPosition] = []
        yaw_r = math.radians(pose.yaw)
        cos_y = math.cos(yaw_r)
        sin_y = math.sin(yaw_r)

        for bb in boxes:
            # use bottom-centre = water contact point
            u = float(bb.cx)
            v = float(bb.cy + bb.h // 2)

            world_xy = self.cam.pixel_to_world(u, v)
            if world_xy is None:
                continue                          # above horizon → skip

            wx, wy = world_xy                     # nadir-relative metres

            # nadir-relative → global ENU
            # wy = forward component  wx = lateral component
            enu_x = pose.x + wy * cos_y - wx * sin_y
            enu_y = pose.y + wy * sin_y + wx * cos_y

            results.append(DebrisPosition(
                x           = enu_x,
                y           = enu_y,
                conf        = bb.conf,
                bbox_area   = bb.area,
                bbox_bottom = int(v),
                img_h       = self.img_h,
            ))

        return results

    def distance_m(self, bb: BoundingBox) -> Optional[float]:
        """Return distance in metres to one detection — for HUD display."""
        u = float(bb.cx)
        v = float(bb.cy + bb.h // 2)
        return self.cam.distance_m(u, v)
