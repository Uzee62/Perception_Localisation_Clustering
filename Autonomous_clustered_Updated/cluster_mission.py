"""
cluster_mission.py — Progressive cluster-based zone mission planner.

CORE DESIGN: Progressive build - clusters form one at a time.

1. First cluster forms quickly (MIN_CELLS_FIRST = 3) → Priority 1
2. Vessel starts sweeping/transiting to cluster 1
3. NEW debris appears → forms cluster 2 → Priority 2 (if not overlapping)
4. NEW debris appears → forms cluster 3 → Priority 3
5. When cluster 1 complete → move to cluster 2, then 3

Key features:
    - No overlap: new clusters exclude cells in frozen/completed zones
    - Progressive: clusters form as debris appears, not all at once
    - Priority: nearest cluster to vessel gets highest priority
    - Frozen: once a cluster is built, its bounding box never changes

DBSCAN tuning (debris field ~12m x 10m):
    EPS          = 6.0m  →  cells within 6m merge → 2-3 large zones
    MIN_SAMPLES  = 3     →  need 3+ cells to form a zone
    MIN_CELLS_FIRST = 3  →  first cluster forms quickly
    MIN_CELLS_NEW   = 3  →  subsequent clusters need 3+ new cells

Zone status lifecycle (one-way, never reversed):
    PENDING → TRANSIT → SWEEPING → DONE
"""

import math
import json
import os
from typing import List, Optional, Tuple, Set
from datatypes import DebrisCluster, WorldCell
from unified_map import UnifiedMap


# ── DBSCAN ────────────────────────────────────────────────────────────────────

def _dbscan(points: List[Tuple[float,float]],
            eps: float, min_samples: int) -> List[int]:
    n, labels, cid = len(points), [-1]*len(points), 0
    def nbrs(i):
        return [j for j in range(n)
                if math.hypot(points[i][0]-points[j][0],
                              points[i][1]-points[j][1]) <= eps]
    visited = [False]*n
    for i in range(n):
        if visited[i]: continue
        visited[i] = True
        nb = nbrs(i)
        if len(nb) < min_samples: continue
        labels[i] = cid
        seed = set(nb)-{i}
        while seed:
            j = seed.pop()
            if not visited[j]:
                visited[j] = True
                nb_j = nbrs(j)
                if len(nb_j) >= min_samples:
                    seed |= set(nb_j)
            if labels[j] == -1:
                labels[j] = cid
        cid += 1
    return labels


# ── LAWNMOWER ─────────────────────────────────────────────────────────────────

def _lawnmower(x_min: float, x_max: float,
               y_min: float, y_max: float,
               lane_spacing: float,
               unified: UnifiedMap) -> List[Tuple[float,float]]:
    wps, y, going_east = [], y_min, True
    while y <= y_max + 1e-6:
        row = [(x_min,y),(x_max,y)] if going_east else [(x_max,y),(x_min,y)]
        for wx,wy in row:
            if not unified.is_blocked(int(wx/unified.RESOLUTION),
                                       int(wy/unified.RESOLUTION)):
                wps.append((wx,wy))
        y += lane_spacing
        going_east = not going_east
    return wps


# ── PLANNER ───────────────────────────────────────────────────────────────────

class ClusterMissionPlanner:

    MIN_CELLS_FIRST   = 10    # First cluster forms quickly
    MIN_CELLS_NEW     = 8    # Subsequent clusters need 8+ new cells (wait for more debris)
    PADDING           = 5.0
    EPS               = 6.0  # Merge nearby debris into clusters
    MIN_SAMPLES       = 10
    LANE_SPACING      = 0.8

    def __init__(self):
        self.zones:         List[DebrisCluster] = []      # All zones (built + pending)
        self._frozen_zones: List[DebrisCluster] = []      # Completed zones (DONE)
        self._assigned_cells: Set[Tuple[int,int]] = set() # Cells already in a zone
        self._next_id:      int  = 0
        self._first_built:  bool = False                  # First cluster built?
        print(f"[CLUSTER] Progressive  eps={self.EPS}m  "
              f"min_samples={self.MIN_SAMPLES}  "
              f"min_cells_first={self.MIN_CELLS_FIRST}  "
              f"min_cells_new={self.MIN_CELLS_NEW}")

    def update(self, debris_world_cells: List[WorldCell],
               unified: UnifiedMap,
               vessel_pos: Tuple[float,float]) -> bool:
        """Returns True when a new zone is built."""
        
        # Filter out cells that are already in zones (frozen OR active)
        available_cells = self._filter_assigned_cells(debris_world_cells)
        
        # Need minimum cells to form a cluster
        min_needed = self.MIN_CELLS_FIRST if not self._first_built else self.MIN_CELLS_NEW
        
        if len(available_cells) < min_needed:
            return False
        
        # Try to build a new cluster from available cells
        new_zone = self._build_single_cluster(available_cells, unified, vessel_pos)
        
        if new_zone is None:
            return False
        
        # Mark these cells as assigned
        for cell in new_zone.member_cells:
            self._assigned_cells.add((cell.gx, cell.gy))
        
        # Add to zones list
        self.zones.append(new_zone)
        self._first_built = True
        
        print(f"\n[CLUSTER] *** NEW ZONE BUILT: Z{new_zone.cluster_id} ***")
        print(f"  centroid=({new_zone.centroid_x:.1f},{new_zone.centroid_y:.1f})")
        print(f"  bbox=[{new_zone.min_x:.1f},{new_zone.max_x:.1f}]×"
              f"[{new_zone.min_y:.1f},{new_zone.max_y:.1f}]")
        print(f"  members={len(new_zone.member_cells)}  wps={len(new_zone.waypoints)}")
        print(f"  Total zones: {len(self.zones)}\n")
        
        # Save zones to JSON
        self._save_zones_to_json()
        
        return True

    def _save_zones_to_json(self, filepath: str = "zones_output.json") -> None:
        """Save all zones to JSON file."""
        zones_data = []
        for z in self.zones:
            zones_data.append({
                "cluster_id": z.cluster_id,
                "status": z.status,
                "centroid": {
                    "x": round(z.centroid_x, 2),
                    "y": round(z.centroid_y, 2)
                },
                "bbox": {
                    "min_x": round(z.min_x, 2),
                    "max_x": round(z.max_x, 2),
                    "min_y": round(z.min_y, 2),
                    "max_y": round(z.max_y, 2)
                },
                "radius": round(z.radius, 2),
                "member_count": len(z.member_cells),
                "waypoints": [{"x": round(wp[0], 2), "y": round(wp[1], 2)} for wp in z.waypoints],
                "wp_index": z.wp_index,
                "priority": round(z.priority, 2),
                "dist_from_vessel": round(z.dist_from_vessel, 2)
            })
        
        with open(filepath, 'w') as f:
            json.dump({"zones": zones_data, "total_zones": len(zones_data)}, f, indent=2)
        print(f"[CLUSTER] Saved {len(zones_data)} zones to {filepath}")

    def _filter_assigned_cells(self, cells: List[WorldCell]) -> List[WorldCell]:
        """Filter out cells that are already assigned to existing zones."""
        return [c for c in cells if (c.gx, c.gy) not in self._assigned_cells]

    def _filter_frozen_cells(self, cells: List[WorldCell]) -> List[WorldCell]:
        """Filter out cells that are inside frozen (completed) zones."""
        if not self._frozen_zones:
            return cells
        
        filtered = []
        for cell in cells:
            ex, ey = cell.gx, cell.gy  # Grid coords
            in_frozen = False
            for zone in self._frozen_zones:
                # Check if cell is within frozen zone's bounding box
                if (zone.min_x - self.PADDING <= ex <= zone.max_x + self.PADDING and
                    zone.min_y - self.PADDING <= ey <= zone.max_y + self.PADDING):
                    in_frozen = True
                    break
            if not in_frozen:
                filtered.append(cell)
        return filtered

    def _build_single_cluster(self, cells: List[WorldCell],
                               unified: UnifiedMap,
                               vessel_pos: Tuple[float,float]) -> Optional[DebrisCluster]:
        """Build a single cluster from available cells."""
        
        points = [unified.wc_to_enu(c) for c in cells]
        labels = _dbscan(points, self.EPS, self.MIN_SAMPLES)

        # Find the best cluster (most cells, closest to vessel)
        clusters: dict = {}
        for idx, label in enumerate(labels):
            if label >= 0:
                clusters.setdefault(label, []).append(idx)

        if not clusters:
            # No valid clusters - treat all as one if enough cells
            if len(cells) >= self.MIN_SAMPLES:
                clusters = {0: list(range(len(cells)))}
            else:
                return None

        # Find best cluster (most members, or closest to vessel)
        best_cluster_idx = max(clusters.keys(), 
                               key=lambda k: (len(clusters[k]), 
                                             -min(math.hypot(points[i][0]-vessel_pos[0], 
                                                             points[i][1]-vessel_pos[1]) 
                                                  for i in clusters[k])))
        
        indices = clusters[best_cluster_idx]
        
        # Calculate cluster properties
        xs = [points[i][0] for i in indices]
        ys = [points[i][1] for i in indices]
        cx = sum(xs)/len(xs)
        cy = sum(ys)/len(ys)

        x_min = min(xs) - self.PADDING
        x_max = max(xs) + self.PADDING
        y_min = min(ys) - self.PADDING
        y_max = max(ys) + self.PADDING
        radius = math.hypot(x_max-x_min, y_max-y_min) / 2

        wps = _lawnmower(x_min, x_max, y_min, y_max,
                          self.LANE_SPACING, unified)

        zone = DebrisCluster(
            cluster_id       = self._next_id,
            centroid_x       = cx,
            centroid_y       = cy,
            radius           = radius,
            min_x            = x_min, max_x = x_max,
            min_y            = y_min, max_y = y_max,
            member_cells     = [cells[i] for i in indices],
            waypoints        = wps,
            wp_index         = 0,
            status           = "PENDING",
            priority         = sum(cells[i].debris_conf for i in indices),
            dist_from_vessel = math.hypot(cx-vessel_pos[0],
                                          cy-vessel_pos[1]),
        )
        self._next_id += 1
        return zone

    def next_zone(self) -> Optional[DebrisCluster]:
        """Get next PENDING zone (highest priority)."""
        pending = [z for z in self.zones if z.status == "PENDING"]
        if not pending:
            return None
        # Return closest to vessel
        return min(pending, key=lambda z: z.dist_from_vessel)

    def set_status(self, zone: DebrisCluster, status: str) -> None:
        print(f"[CLUSTER] Zone {zone.cluster_id}: {zone.status} → {status}")
        zone.status = status
        
        # If zone is DONE, add to frozen zones
        if status == "DONE" and zone not in self._frozen_zones:
            self._frozen_zones.append(zone)
            print(f"[CLUSTER] Zone {zone.cluster_id} FROZEN (excluded from future clustering)")

    def active_zone_count(self) -> int:
        return sum(1 for z in self.zones
                   if z.status in ("PENDING","TRANSIT","SWEEPING"))

    def total_zone_count(self) -> int:
        return len(self.zones)

    def done_zone_count(self) -> int:
        return sum(1 for z in self.zones if z.status == "DONE")

    def is_built(self) -> bool:
        """Returns True if at least one zone has been built."""
        return self._first_built

    def has_pending_zones(self) -> bool:
        """Returns True if there are pending zones to process."""
        return any(z.status == "PENDING" for z in self.zones)
