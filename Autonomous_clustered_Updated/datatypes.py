"""
datatypes.py — Shared data structures for the autonomous vessel pipeline.
"""

from dataclasses import dataclass, field
from typing import List, Tuple, Optional


@dataclass
class GPSFix:
    lat:  float
    lon:  float
    hdop: float


@dataclass
class IMUReading:
    yaw:   float
    pitch: float
    roll:  float
    ax:    float
    ay:    float


@dataclass
class LidarPoint:
    r:     float
    theta: float
    z:     float = 0.0


@dataclass
class Pose:
    x:   float
    y:   float
    yaw: float
    cov: float = 1.0


@dataclass
class BoundingBox:
    cx:    int
    cy:    int
    w:     int
    h:     int
    conf:  float
    label: str

    @property
    def area(self) -> int:
        return self.w * self.h

    @property
    def bottom_y(self) -> int:
        return self.cy + self.h // 2


@dataclass
class DebrisPosition:
    x:           float
    y:           float
    conf:        float
    bbox_area:   int   = 0
    bbox_bottom: int   = 0
    img_h:       int   = 480


@dataclass
class DebrisCell:
    gx:            int
    gy:            int
    confidence:    float
    confirmed:     bool  = False
    collected:     bool  = False
    avg_bbox_area: float = 0.0
    last_seen:     int   = 0


@dataclass
class CostCell:
    gx:            int
    gy:            int
    obstacle_conf: float = 0.0
    height:        float = 0.0
    inflated:      bool  = False
    last_seen:     int   = 0


@dataclass
class WorldCell:
    gx: int
    gy: int
    debris_conf:        float = 0.0
    debris_confirmed:   bool  = False
    debris_collected:   bool  = False
    debris_bbox_area:   float = 0.0
    debris_last_seen:   int   = 0
    obstacle_conf:      float = 0.0
    obstacle_height:    float = 0.0
    obstacle_inflated:  bool  = False
    obstacle_last_seen: int   = 0
    cell_type:          str   = "FREE"
    # FREE | DEBRIS | OBSTACLE | DEBRIS+OBSTACLE


@dataclass
class DebrisCluster:
    cluster_id:       int
    centroid_x:       float
    centroid_y:       float
    radius:           float
    # bounding box of member cells
    min_x:            float = 0.0
    max_x:            float = 0.0
    min_y:            float = 0.0
    max_y:            float = 0.0
    member_cells:     List[WorldCell] = field(default_factory=list)
    waypoints:        List[Tuple[float,float]] = field(default_factory=list)
    wp_index:         int   = 0
    # status: PENDING → TRANSIT → SWEEPING → DONE
    status:           str   = "PENDING"
    priority:         float = 0.0
    dist_from_vessel: float = 0.0


@dataclass
class NavCommand:
    cmd:     str
    # SWEEP | TRANSIT | ZONE_SWEEP | COLLECT | AVOID | MISSION_COMPLETE
    target:  Optional[Tuple[float,float]] = None
    dist:    Optional[float]              = None
    bearing: Optional[float]             = None
    speed:   Optional[float]             = None
    zone_id: Optional[int]               = None

    def to_dict(self) -> dict:
        d = {"cmd": self.cmd}
        if self.target  is not None: d["target"]  = self.target
        if self.dist    is not None: d["dist"]     = self.dist
        if self.bearing is not None: d["bearing"]  = self.bearing
        if self.speed   is not None: d["speed"]    = self.speed
        if self.zone_id is not None: d["zone_id"]  = self.zone_id
        return d
