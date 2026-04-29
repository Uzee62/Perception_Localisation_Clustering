"""
costmap_builder.py — LiDAR point cloud → obstacle occupancy grid (Layer 01b).

INPUT
─────
List[LidarPoint]  — raw polar returns from sensor_sim (or real LiDAR driver)
Pose              — current vessel EKF pose (needed to rotate body→ENU)

WHAT IT DOES
────────────
1. Convert each LidarPoint from vessel body-frame polar (r, theta)
   to ENU Cartesian (x, y) using the vessel heading from Pose.

2. Snap each ENU point to the same 2m grid as fusion_map.

3. Accumulate obstacle confidence per cell — just like fusion_map does
   for debris.  A single LiDAR spike doesn't immediately block a cell;
   it needs OBSTACLE_THRESH hits to confirm.  This filters wave spikes.

4. Inflate confirmed obstacle cells outward by INFLATE_CELLS grid steps.
   This creates a safety buffer so the vessel never plans a path that
   clips the edge of an obstacle.

5. Decay and prune cells that haven't been seen for STALE_FRAMES frames.
   Obstacles that disappear (a boat moves away) eventually clear.

OUTPUT
──────
Dict[(gx,gy) → CostCell]  — passed to unified_map every frame.

Height filtering
────────────────
LidarPoint.z is used to ignore returns near z=0 that are likely waves.
Only returns with z > HEIGHT_MIN_M are treated as real obstacles.
"""

import math
from typing import Dict, List, Tuple

from datatypes import CostCell, LidarPoint, Pose


class CostmapBuilder:

    RESOLUTION    = 1.0      # metres per grid cell — must match fusion_map
    HIT_INC       = 0.30     # confidence added per LiDAR hit
    DECAY         = 0.02     # confidence lost per frame
    OBSTACLE_THRESH = 0.50   # confidence to mark cell OCCUPIED
    STALE_THRESH  = 0.05     # prune cells below this
    INFLATE_CELLS = 1        # cells to inflate (1 cell = 2m buffer)
    HEIGHT_MIN_M  = 0.10     # ignore returns below this height (wave filter)
    MAX_RANGE_M   = 25.0     # ignore returns beyond this range

    def __init__(self):
        self.cells: Dict[Tuple[int,int], CostCell] = {}
        self._frame_no: int = 0

    # ── ────────────────────────────────────────────────────────────

    def update(self, points: List[LidarPoint], pose: Pose) -> None:
        """
        Process one LiDAR sweep and update the obstacle grid.

        Parameters
        ----------
        points : raw LidarPoint list from sensor_sim.lidar()
        pose   : current EKF vessel pose
        """
        self._frame_no += 1
        hit_cells: set = set()

        for pt in points:
            # filter by range and height
            if pt.r > self.MAX_RANGE_M:
                continue
            if pt.z < self.HEIGHT_MIN_M:
                continue   # wave spike — ignore

            # polar body-frame → ENU
            # theta=0 is vessel forward, vessel yaw rotates into ENU
            world_angle = math.radians(pose.yaw + pt.theta)
            ex = pose.x + pt.r * math.cos(world_angle)
            ey = pose.y + pt.r * math.sin(world_angle)

            gx, gy = self._to_grid(ex, ey)
            key    = (gx, gy)

            if key not in self.cells:
                self.cells[key] = CostCell(gx=gx, gy=gy)

            cell = self.cells[key]
            cell.obstacle_conf = min(1.0, cell.obstacle_conf + self.HIT_INC)
            cell.height        = max(cell.height, pt.z)
            cell.inflated      = False
            cell.last_seen     = self._frame_no
            hit_cells.add(key)

        # ── inflate confirmed obstacle cells ──────────────────────────────
        self._inflate(hit_cells)

        # ── decay and prune ───────────────────────────────────────────────
        stale = []
        for key, cell in self.cells.items():
            if key not in hit_cells:
                cell.obstacle_conf = max(0.0, cell.obstacle_conf - self.DECAY)
            if cell.obstacle_conf < self.STALE_THRESH:
                stale.append(key)
        for k in stale:
            del self.cells[k]

    def get_cells(self) -> Dict[Tuple[int,int], CostCell]:
        """Return current obstacle grid — consumed by unified_map."""
        return self.cells

    def is_obstacle(self, gx: int, gy: int) -> bool:
        """Quick check used by navigator for single-cell queries."""
        cell = self.cells.get((gx, gy))
        if cell is None:
            return False
        return cell.obstacle_conf >= self.OBSTACLE_THRESH or cell.inflated

    # ── private ───────────────────────────────────────────────────────────────

    def _inflate(self, confirmed_keys: set) -> None:
        """
        For every confirmed obstacle cell, mark neighbouring cells as
        inflated safety buffer.  Inflated cells are impassable but have
        obstacle_conf=0 so they can be distinguished from real hits.
        """
        inflate_keys = set()
        for key in confirmed_keys:
            cell = self.cells.get(key)
            if cell is None or cell.obstacle_conf < self.OBSTACLE_THRESH:
                continue
            gx, gy = key
            for dx in range(-self.INFLATE_CELLS, self.INFLATE_CELLS + 1):
                for dy in range(-self.INFLATE_CELLS, self.INFLATE_CELLS + 1):
                    if dx == 0 and dy == 0:
                        continue
                    neighbour = (gx + dx, gy + dy)
                    if neighbour not in self.cells:
                        inflate_keys.add(neighbour)

        for key in inflate_keys:
            gx, gy = key
            if key not in self.cells:
                self.cells[key] = CostCell(gx=gx, gy=gy, inflated=True,
                                           last_seen=self._frame_no)

    def _to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return int(x / self.RESOLUTION), int(y / self.RESOLUTION)
