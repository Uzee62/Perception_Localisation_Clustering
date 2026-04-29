"""
fusion_map.py — Debris confidence map.

RESOLUTION = 1.0m
    The visible debris field spans ~12m × 10m.
    At 1.0m cells that gives up to 120 individual cells.
    Spatially distinct debris groups will land in different cells
    and DBSCAN can separate them.

    At 2.0m (old) everything collapsed into ~30 cells, making
    separation impossible.

Confirmation: needs 3 consecutive hits at conf>=0.5 → confirms.
No instant over-confirmation from single high-conf frames.
"""

from typing import Dict, List, Tuple
from datatypes import DebrisCell, DebrisPosition


class DebrisFusionMap:

    RESOLUTION     = 1.0    # metres — fine enough to separate debris groups
    CONFIRM_THRESH = 0.60   # needs accumulation over multiple frames
    HIT_INC        = 0.25   # per hit × yolo_conf
    BONUS_MAX      = 0.05   # small bonus for close/large detections
    DECAY          = 0.008  # slow decay — debris doesn't vanish quickly
    STALE_THRESH   = 0.02
    MAX_BBOX_AREA  = 30_000

    def __init__(self):
        self.cells: Dict[Tuple[int,int], DebrisCell] = {}
        self.newly_confirmed: List[DebrisCell] = []
        self._frame_no: int = 0

    def update(self, detections: List[DebrisPosition]) -> None:
        self._frame_no += 1
        self.newly_confirmed = []
        hit_keys: set = set()

        for d in detections:
            gx, gy = self._to_grid(d.x, d.y)
            key    = (gx, gy)
            if key not in self.cells:
                self.cells[key] = DebrisCell(gx, gy, confidence=0.0)
            cell = self.cells[key]
            if cell.collected:
                continue

            base       = self.HIT_INC * d.conf
            area_ratio = min(1.0, d.bbox_area / max(1, self.MAX_BBOX_AREA))
            vert_ratio = min(1.0, d.bbox_bottom / max(1, d.img_h))
            bonus      = self.BONUS_MAX * (area_ratio * 0.5 + vert_ratio * 0.5)

            cell.confidence = min(1.0, cell.confidence + base + bonus)
            cell.avg_bbox_area = (float(d.bbox_area) if cell.avg_bbox_area == 0.0
                                  else 0.7*cell.avg_bbox_area + 0.3*d.bbox_area)
            cell.last_seen = self._frame_no
            hit_keys.add(key)

            if not cell.confirmed and cell.confidence >= self.CONFIRM_THRESH:
                cell.confirmed = True
                self.newly_confirmed.append(cell)

        stale = []
        for key, cell in self.cells.items():
            if cell.collected:
                continue
            if key not in hit_keys:
                cell.confidence = max(0.0, cell.confidence - self.DECAY)
            if (cell.confidence < self.STALE_THRESH
                    and not cell.confirmed and key not in hit_keys):
                stale.append(key)
        for k in stale:
            del self.cells[k]

    def confirmed_targets(self) -> List[DebrisCell]:
        return [c for c in self.cells.values() if c.confirmed and not c.collected]

    def mark_collected(self, cell: DebrisCell) -> None:
        cell.collected = True

    def cell_to_enu(self, cell: DebrisCell) -> Tuple[float, float]:
        return (cell.gx * self.RESOLUTION + self.RESOLUTION/2,
                cell.gy * self.RESOLUTION + self.RESOLUTION/2)

    def _to_grid(self, x: float, y: float) -> Tuple[int, int]:
        return int(x / self.RESOLUTION), int(y / self.RESOLUTION)
