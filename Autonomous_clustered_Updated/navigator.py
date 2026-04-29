"""
navigator.py — Mission state machine.

Strict lifecycle per zone:
    SWEEP (global search) → wait until cluster.is_built()
    TRANSIT → head to zone centroid
    ZONE_SWEEP → lawnmower inside zone bounding box
    COLLECT → triggered only from ZONE_SWEEP when debris within COLLECT_DIST
    AVOID → obstacle blocking path

Key: vessel stays in SWEEP until zones are built.
     Once built, processes zones one at a time: TRANSIT → ZONE_SWEEP → DONE.
     COLLECT only fires from inside ZONE_SWEEP.
"""

import math
from typing import List, Optional, Tuple
from datatypes import DebrisCluster, NavCommand, Pose
from cluster_mission import ClusterMissionPlanner
from unified_map import UnifiedMap


class Navigator:

    SWEEP_SPEED   = 0.8
    TRANSIT_SPEED = 2.0
    ZONE_SPEED    = 0.4
    COLLECT_SPEED = 0.2

    WP_ACCEPT    = 1.0
    COLLECT_DIST = 1.5

    def __init__(self,
                 area_size:    float = 50.0,
                 lane_spacing: float = 8.0):

        self.collected = 0
        self.speed     = self.SWEEP_SPEED

        self._sweep_wps = self._gen_sweep(area_size, lane_spacing)
        self._sweep_idx = 0

        self.cluster = ClusterMissionPlanner()

        self._state:        str                     = "SWEEP"
        self._current_zone: Optional[DebrisCluster] = None
        self._avoid_frames: int                     = 0

    def step(self, pose: Pose, unified: UnifiedMap) -> dict:
        debris = unified.debris_cells()

        # update cluster — returns True when a NEW zone is built
        new_zone_built = self.cluster.update(
            debris_world_cells = debris,
            unified            = unified,
            vessel_pos         = (pose.x, pose.y),
        )

        # New zone built while in SWEEP → switch to first zone
        if new_zone_built and self._state == "SWEEP":
            nz = self.cluster.next_zone()
            if nz:
                self._current_zone = nz
                self._state        = "TRANSIT"
                self.speed         = self.TRANSIT_SPEED
                self.cluster.set_status(nz, "TRANSIT")

        # New zone built while in TRANSIT/ZONE_SWEEP → just add to queue
        # (will be picked up when current zone completes via _advance)
        # No action needed - zones are queued automatically

        return self._run_state(pose, unified).to_dict()

    def _run_state(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        if   self._state == "SWEEP":      return self._do_sweep(pose, unified)
        elif self._state == "TRANSIT":    return self._do_transit(pose, unified)
        elif self._state == "ZONE_SWEEP": return self._do_zone_sweep(pose, unified)
        elif self._state == "COLLECT":    return self._do_collect(pose, unified)
        elif self._state == "AVOID":      return self._do_avoid(pose, unified)
        return NavCommand(cmd="MISSION_COMPLETE", speed=0.0)

    def _do_sweep(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        # if zones already built but we're still in SWEEP, pick next zone
        if self.cluster.is_built():
            nz = self.cluster.next_zone()
            if nz:
                self._current_zone = nz
                self._state        = "TRANSIT"
                self.speed         = self.TRANSIT_SPEED
                self.cluster.set_status(nz, "TRANSIT")
                return self._do_transit(pose, unified)
            return NavCommand(cmd="MISSION_COMPLETE", speed=0.0)

        if self._sweep_idx >= len(self._sweep_wps):
            return NavCommand(cmd="MISSION_COMPLETE", speed=0.0)

        wp   = self._sweep_wps[self._sweep_idx]
        dist = math.hypot(wp[0]-pose.x, wp[1]-pose.y)
        gx, gy = int(wp[0]/unified.RESOLUTION), int(wp[1]/unified.RESOLUTION)

        if unified.is_blocked(gx, gy):
            self._state = "AVOID"
            return NavCommand(cmd="AVOID", target=wp, dist=dist, speed=0.0)

        if dist < self.WP_ACCEPT:
            self._sweep_idx += 1

        bearing = math.degrees(math.atan2(wp[1]-pose.y, wp[0]-pose.x))
        self.speed = self.SWEEP_SPEED
        return NavCommand(cmd="SWEEP", target=wp, dist=dist,
                          bearing=bearing, speed=self.speed)

    def _do_transit(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        if self._current_zone is None:
            self._state = "SWEEP"
            return self._do_sweep(pose, unified)

        z      = self._current_zone
        tx, ty = z.centroid_x, z.centroid_y
        dist   = math.hypot(tx-pose.x, ty-pose.y)

        # entered zone bounding box → start lawnmower
        in_box = (z.min_x <= pose.x <= z.max_x and
                  z.min_y <= pose.y <= z.max_y)
        if in_box or dist <= z.radius:
            self._state = "ZONE_SWEEP"
            z.wp_index  = 0
            self.speed  = self.ZONE_SPEED
            self.cluster.set_status(z, "SWEEPING")
            return NavCommand(cmd="ZONE_SWEEP", target=(tx,ty), dist=dist,
                              zone_id=z.cluster_id, speed=self.speed)

        gx, gy = int(tx/unified.RESOLUTION), int(ty/unified.RESOLUTION)
        if unified.is_blocked(gx, gy):
            self._state = "AVOID"
            return NavCommand(cmd="AVOID", target=(tx,ty), dist=dist,
                              speed=0.0, zone_id=z.cluster_id)

        bearing    = math.degrees(math.atan2(ty-pose.y, tx-pose.x))
        self.speed = self.TRANSIT_SPEED
        return NavCommand(cmd="TRANSIT", target=(tx,ty), dist=dist,
                          bearing=bearing, speed=self.speed,
                          zone_id=z.cluster_id)

    def _do_zone_sweep(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        zone = self._current_zone
        if zone is None or zone.status == "DONE":
            return self._advance(pose)

        if zone.wp_index >= len(zone.waypoints):
            self.cluster.set_status(zone, "DONE")
            return self._advance(pose)

        wp   = zone.waypoints[zone.wp_index]
        dist = math.hypot(wp[0]-pose.x, wp[1]-pose.y)
        gx, gy = int(wp[0]/unified.RESOLUTION), int(wp[1]/unified.RESOLUTION)

        if unified.is_blocked(gx, gy):
            zone.wp_index += 1
            return NavCommand(cmd="ZONE_SWEEP", target=wp, dist=dist,
                              zone_id=zone.cluster_id, speed=self.speed)

        # COLLECT only fires from ZONE_SWEEP
        for wc in unified.debris_cells():
            ex, ey = unified.wc_to_enu(wc)
            if math.hypot(ex-pose.x, ey-pose.y) <= self.COLLECT_DIST:
                self._state = "COLLECT"
                self.speed  = self.COLLECT_SPEED
                return NavCommand(cmd="COLLECT", target=(ex,ey), dist=dist,
                                  zone_id=zone.cluster_id, speed=self.speed)

        if dist < self.WP_ACCEPT:
            zone.wp_index += 1

        bearing    = math.degrees(math.atan2(wp[1]-pose.y, wp[0]-pose.x))
        self.speed = self.ZONE_SPEED
        return NavCommand(cmd="ZONE_SWEEP", target=wp, dist=dist,
                          bearing=bearing, zone_id=zone.cluster_id,
                          speed=self.speed)

    def _do_collect(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        for wc in list(unified.debris_cells()):
            ex, ey = unified.wc_to_enu(wc)
            if math.hypot(ex-pose.x, ey-pose.y) <= self.COLLECT_DIST:
                wc.debris_collected = True
                wc.cell_type        = "FREE"
                self.collected     += 1
        self._state = "ZONE_SWEEP"
        self.speed  = self.ZONE_SPEED
        return NavCommand(cmd="COLLECT", speed=self.speed,
                          zone_id=(self._current_zone.cluster_id
                                   if self._current_zone else None))

    def _do_avoid(self, pose: Pose, unified: UnifiedMap) -> NavCommand:
        MAX = 25
        self._avoid_frames += 1
        self.speed = 0.0

        if self._current_zone:
            tx, ty = self._current_zone.centroid_x, self._current_zone.centroid_y
            gx, gy = int(tx/unified.RESOLUTION), int(ty/unified.RESOLUTION)
            if not unified.is_blocked(gx, gy):
                self._state = "TRANSIT"
                self._avoid_frames = 0
                return self._do_transit(pose, unified)
            if self._avoid_frames >= MAX:
                self.cluster.set_status(self._current_zone, "DONE")
                self._avoid_frames = 0
                return self._advance(pose)
            dist = math.hypot(tx-pose.x, ty-pose.y)
            return NavCommand(cmd="AVOID", speed=0.0, dist=dist,
                              zone_id=self._current_zone.cluster_id)

        self._sweep_idx   += 1
        self._state        = "SWEEP"
        self._avoid_frames = 0
        return self._do_sweep(pose, unified)

    def _advance(self, pose: Pose) -> NavCommand:
        nz = self.cluster.next_zone()
        if nz:
            self._current_zone = nz
            self._state        = "TRANSIT"
            self.speed         = self.TRANSIT_SPEED
            self.cluster.set_status(nz, "TRANSIT")
            print(f"[NAV] → Zone {nz.cluster_id}  "
                  f"({nz.centroid_x:.1f},{nz.centroid_y:.1f})  "
                  f"wps={len(nz.waypoints)}")
            return NavCommand(cmd="TRANSIT",
                              target=(nz.centroid_x, nz.centroid_y),
                              zone_id=nz.cluster_id, speed=self.speed)
        self._current_zone = None
        self._state        = "SWEEP"
        self.speed         = self.SWEEP_SPEED
        return NavCommand(cmd="MISSION_COMPLETE", speed=0.0)

    @staticmethod
    def _gen_sweep(area: float, spacing: float) -> List[Tuple[float,float]]:
        wps, x, going_north = [], 0.0, True
        while x <= area:
            wps.append((x, area if going_north else 0.0))
            x += spacing
            wps.append((x, 0.0 if going_north else area))
            going_north = not going_north
        return wps
