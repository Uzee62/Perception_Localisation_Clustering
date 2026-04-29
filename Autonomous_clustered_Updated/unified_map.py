"""
unified_map.py — Unified world map merging debris + obstacle channels.

RESOLUTION = 1.0m  (must match fusion_map.py)
"""

import math
from typing import Dict, List, Tuple
from datatypes import CostCell, DebrisCell, Pose, WorldCell


class UnifiedMap:

    RESOLUTION      = 1.0
    OBSTACLE_THRESH = 0.50

    def __init__(self):
        self.cells: Dict[Tuple[int,int], WorldCell] = {}

    def update(self,
               debris_cells:  List[DebrisCell],
               debris_enu_fn,
               cost_cells:    Dict[Tuple[int,int], CostCell],
               pose:          Pose) -> None:

        all_keys   = set()
        debris_map: Dict[Tuple[int,int], DebrisCell] = {}
        for dc in debris_cells:
            key = (dc.gx, dc.gy)
            debris_map[key] = dc
            all_keys.add(key)
        all_keys |= set(cost_cells.keys())

        new_cells: Dict[Tuple[int,int], WorldCell] = {}
        for key in all_keys:
            gx, gy = key
            wc = WorldCell(gx=gx, gy=gy)

            dc = debris_map.get(key)
            if dc:
                wc.debris_conf       = dc.confidence
                wc.debris_confirmed  = dc.confirmed
                wc.debris_collected  = dc.collected
                wc.debris_bbox_area  = dc.avg_bbox_area
                wc.debris_last_seen  = dc.last_seen

            cc = cost_cells.get(key)
            if cc:
                wc.obstacle_conf      = cc.obstacle_conf
                wc.obstacle_height    = cc.height
                wc.obstacle_inflated  = cc.inflated
                wc.obstacle_last_seen = cc.last_seen

            wc.cell_type = self._compute_type(wc)
            new_cells[key] = wc

        self.cells = new_cells

    def debris_cells(self) -> List[WorldCell]:
        return [c for c in self.cells.values() if c.cell_type == "DEBRIS"]

    def obstacle_cells(self) -> List[WorldCell]:
        return [c for c in self.cells.values()
                if c.cell_type in ("OBSTACLE","DEBRIS+OBSTACLE")]

    def is_blocked(self, gx: int, gy: int) -> bool:
        wc = self.cells.get((gx, gy))
        if wc is None:
            return False
        return (wc.cell_type in ("OBSTACLE","DEBRIS+OBSTACLE")
                or wc.obstacle_inflated)

    def cell_to_enu(self, gx: int, gy: int) -> Tuple[float,float]:
        return (gx*self.RESOLUTION + self.RESOLUTION/2,
                gy*self.RESOLUTION + self.RESOLUTION/2)

    def wc_to_enu(self, wc: WorldCell) -> Tuple[float,float]:
        return self.cell_to_enu(wc.gx, wc.gy)

    def dist_to_vessel(self, wc: WorldCell, pose: Pose) -> float:
        ex, ey = self.wc_to_enu(wc)
        return math.hypot(ex-pose.x, ey-pose.y)

    def _compute_type(self, wc: WorldCell) -> str:
        has_debris   = wc.debris_confirmed and not wc.debris_collected
        has_obstacle = (wc.obstacle_conf >= self.OBSTACLE_THRESH
                        or wc.obstacle_inflated)
        if has_debris and has_obstacle: return "DEBRIS+OBSTACLE"
        if has_debris:                  return "DEBRIS"
        if has_obstacle:                return "OBSTACLE"
        return "FREE"
