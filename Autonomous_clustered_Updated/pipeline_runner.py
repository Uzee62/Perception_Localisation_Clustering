"""
pipeline_runner.py — Autonomous vessel pipeline.

Zone display on video frame:
    PENDING  → yellow rectangle + "ZN [P]"
    TRANSIT  → cyan rectangle  + "ZN [T]"
    SWEEPING → green rectangle + "ZN [S]" + lawnmower dots
    DONE     → grey rectangle  + "ZN [D]"

Zones appear on frame only after they are built (frame ~60-80).
Before that, only YOLO boxes and HUD are shown.
"""

import argparse, os, sys, time, math
from typing import Optional, List
import cv2
import numpy as np

from datatypes       import BoundingBox, Pose
from sensor_sim      import SensorSimulator
from ekf_localizer   import EKFLocalizer
from yolo_layer      import YOLODetectionLayer
from ipm_localizer   import IPMDebrisLocalizer
from fusion_map      import DebrisFusionMap
from costmap_builder import CostmapBuilder
from unified_map     import UnifiedMap
from navigator       import Navigator


STATUS_COLORS = {
    "PENDING":  (0,   200, 255),
    "TRANSIT":  (255, 200, 0  ),
    "SWEEPING": (0,   255, 80 ),
    "DONE":     (70,  70,  70 ),
}
STATUS_SHORT = {"PENDING":"P","TRANSIT":"T","SWEEPING":"S","DONE":"D"}


def enu_to_pixel(ex, ey, pose, cam):
    dx, dy = ex-pose.x, ey-pose.y
    yr = math.radians(pose.yaw)
    cy, sy = math.cos(yr), math.sin(yr)
    wx = -dx*sy + dy*cy
    wy =  dx*cy + dy*sy
    w3 = np.array([wx, wy, 0.0], dtype=np.float64)
    cp = cam.R @ (w3 - cam.C_world)
    if cp[2] <= 0:
        return None
    u = int(cam.fx*cp[0]/cp[2] + cam.cx)
    v = int(cam.fy*cp[1]/cp[2] + cam.cy)
    H, W = cam.H, cam.W
    if 0 <= u < W and 0 <= v < H:
        return u, v
    return None


def draw_zones(frame, nav, ipm, pose):
    h, w = frame.shape[:2]
    for zone in nav.cluster.zones:
        col   = STATUS_COLORS.get(zone.status, (200,200,200))
        thick = 2 if zone.status in ("TRANSIT","SWEEPING") else 1
        tag   = STATUS_SHORT.get(zone.status,"?")

        # project 4 corners of bounding box onto image
        corners = [(zone.min_x, zone.min_y), (zone.max_x, zone.min_y),
                   (zone.max_x, zone.max_y), (zone.min_x, zone.max_y)]
        pts_px  = []
        for ex, ey in corners:
            p = enu_to_pixel(ex, ey, pose, ipm.cam)
            if p:
                pts_px.append(p)

        if len(pts_px) >= 3:
            arr = np.array(pts_px, dtype=np.int32)
            cv2.polylines(frame, [arr], True, col, thick, cv2.LINE_AA)

        # centroid dot + label
        cp = enu_to_pixel(zone.centroid_x, zone.centroid_y, pose, ipm.cam)
        if cp:
            cv2.circle(frame, cp, 5, col, -1)
            dist = math.hypot(zone.centroid_x-pose.x, zone.centroid_y-pose.y)
            cv2.putText(frame,
                        f"Z{zone.cluster_id}[{tag}] {dist:.1f}m",
                        (cp[0]+6, cp[1]-6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1, cv2.LINE_AA)

        # lawnmower waypoints — only for SWEEPING zone
        if zone.status == "SWEEPING":
            for i, (wpx, wpy) in enumerate(zone.waypoints):
                pp = enu_to_pixel(wpx, wpy, pose, ipm.cam)
                if pp:
                    is_cur = (i == zone.wp_index)
                    cv2.circle(frame, pp, 3 if is_cur else 2,
                               (0,220,255) if is_cur else (0,100,40), -1)


def draw_hud(frame, pose, nav_cmd, unified, nav, ipm, boxes, n_ipm, frame_no):
    h, w    = frame.shape[:2]
    overlay = frame.copy()
    SW      = 290
    cv2.rectangle(overlay, (0,0), (SW,h), (0,0,0), -1)
    cv2.addWeighted(overlay, 0.55, frame, 0.45, 0, frame)

    def T(s, y, col=(215,215,215), sc=0.43, th=1):
        cv2.putText(frame, s, (8,y), cv2.FONT_HERSHEY_SIMPLEX,
                    sc, col, th, cv2.LINE_AA)

    T("AUTONOMOUS VESSEL", 20, (0,215,255), 0.50, 2)
    T("-"*24, 30, (45,45,45))
    T(f"Frame    : {frame_no}",                       48)
    T(f"Pose ENU : ({pose.x:+.1f},{pose.y:+.1f}) m", 64)
    T(f"Heading  : {pose.yaw:+.1f} deg",              80)
    T("-"*24, 92, (45,45,45))

    T(f"YOLO dets: {len(boxes)}", 108)
    y = 122
    for bb in boxes[:4]:
        d  = ipm.distance_m(bb)
        ds = f"{d:.1f}m" if d else "N/A"
        T(f"  {bb.label[:8]} {bb.conf:.2f} {ds}", y, (120,255,120)); y+=14

    y = max(y+4, 196)
    dc = unified.debris_cells()
    oc = unified.obstacle_cells()
    T(f"Confirmed: {len(dc)} cells", y, (0,255,120)); y+=16
    T(f"Obstacles: {len(oc)} cells", y, (80,100,255)); y+=16
    T(f"Collected: {nav.collected}", y, (0,255,0)); y+=16

    T("-"*24, y, (45,45,45)); y+=12

    if not nav.cluster.is_built():
        need = nav.cluster.MIN_CELLS_FIRST - len(dc)
        T(f"Waiting for {max(0,need)} more cells", y, (200,200,80)); y+=16
    else:
        T(f"ZONES: {nav.cluster.active_zone_count()} active / "
          f"{nav.cluster.total_zone_count()} total", y, (255,200,60)); y+=16
        for z in nav.cluster.zones:
            col  = STATUS_COLORS.get(z.status,(200,200,200))
            dist = math.hypot(z.centroid_x-pose.x, z.centroid_y-pose.y)
            T(f"  Z{z.cluster_id}[{STATUS_SHORT[z.status]}] "
              f"({z.centroid_x:.0f},{z.centroid_y:.0f}) "
              f"{dist:.0f}m wp{z.wp_index}/{len(z.waypoints)}", y, col); y+=13

    T("-"*24, y, (45,45,45)); y+=12

    cmd  = nav_cmd.get("cmd","–")
    ccol = {"COLLECT":(0,200,0),"TRANSIT":(255,200,0),"SWEEP":(180,180,180),
            "ZONE_SWEEP":(80,200,255),"AVOID":(60,60,255),
            "MISSION_COMPLETE":(0,255,0)}.get(cmd,(215,215,215))
    T(f"CMD: {cmd}", y, ccol, 0.48, 2); y+=20
    for k in ("zone_id","target","dist","speed"):
        if k not in nav_cmd: continue
        v = nav_cmd[k]
        if   k=="target":  T(f"  tgt=({v[0]:.1f},{v[1]:.1f})m",y); y+=13
        elif k=="dist":    T(f"  dist={v:.1f}m",               y); y+=13
        elif k=="speed":   T(f"  spd={v:.1f}m/s",              y); y+=13
        elif k=="zone_id": T(f"  zone=Z{v}",                   y); y+=13

    # mini-map
    MS, MX, MY = 130, 8, h-142
    SCAL = MS/30.0
    cv2.rectangle(frame,(MX,MY),(MX+MS,MY+MS),(18,18,18),-1)
    cv2.rectangle(frame,(MX,MY),(MX+MS,MY+MS),(50,50,50),1)
    T("MAP", MY-10, (45,45,45), 0.36)

    def mp(ex,ey):
        return (MX+int((ex-pose.x+15)*SCAL),
                MY+MS-int((ey-pose.y+5)*SCAL))

    for wc in unified.cells.values():
        ex,ey = unified.wc_to_enu(wc)
        px,py = mp(ex,ey)
        if not (MX<px<MX+MS and MY<py<MY+MS): continue
        if   wc.cell_type=="DEBRIS":   cv2.circle(frame,(px,py),2,(0,255,100),-1)
        elif wc.cell_type=="OBSTACLE": cv2.rectangle(frame,(px-1,py-1),(px+1,py+1),(80,80,255),-1)

    for z in nav.cluster.zones:
        col = STATUS_COLORS.get(z.status,(200,200,200))
        p1 = mp(z.min_x, z.min_y)
        p2 = mp(z.max_x, z.max_y)
        cv2.rectangle(frame, p1, p2, col, 1)
        cmp = mp(z.centroid_x, z.centroid_y)
        if MX<cmp[0]<MX+MS and MY<cmp[1]<MY+MS:
            cv2.putText(frame, f"Z{z.cluster_id}",
                        (cmp[0]+2, cmp[1]-2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.28, col, 1)

    vx,vy = mp(pose.x,pose.y)
    cv2.circle(frame,(vx,vy),4,(0,215,255),-1)
    return frame


def run_pipeline(video_path, model_path, conf, device, show, out_path):
    cap = cv2.VideoCapture(video_path)
    if not cap.isOpened():
        sys.exit(f"[ERROR] Cannot open: {video_path}")

    fps   = cap.get(cv2.CAP_PROP_FPS) or 25.0
    vid_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    vid_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    dt    = 1.0/fps

    print(f"\n{'='*60}")
    print(f"  VIDEO  : {os.path.basename(video_path)}")
    print(f"  RES    : {vid_w}x{vid_h}  FPS:{fps:.0f}  Frames:{total}")
    print(f"  MODEL  : {os.path.basename(model_path)}")
    print(f"{'='*60}\n")

    writer = None
    if out_path:
        writer = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*"mp4v"),
                                 fps, (vid_w, vid_h))
        print(f"[OUT] → {out_path}")

    yolo    = YOLODetectionLayer(model_path, conf, device=device)
    sensor  = SensorSimulator()
    ekf     = EKFLocalizer()
    ipm     = IPMDebrisLocalizer(img_w=vid_w, img_h=vid_h)
    fusion  = DebrisFusionMap()
    costmap = CostmapBuilder()
    umap    = UnifiedMap()
    nav     = Navigator()

    frame_no = 0
    t_start  = time.time()
    print(f"  RUNNING — press Q to quit\n{'─'*60}\n")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("\n[PIPELINE] End of video.")
            break
        frame_no += 1

        sensor.update_truth(ekf.pose())
        imu_data  = sensor.imu()
        gps_data  = sensor.gps()
        lidar_pts = sensor.lidar()

        ekf.predict(imu_data, dt, nav.speed)
        if frame_no % 5 == 0:
            ekf.update(gps_data)
        pose = ekf.pose()

        boxes, annotated = yolo.detect(frame)
        debris_pos       = ipm.project(boxes, pose)
        fusion.update(debris_pos)
        costmap.update(lidar_pts, pose)
        umap.update(list(fusion.cells.values()),
                    fusion.cell_to_enu,
                    costmap.get_cells(), pose)

        nav_cmd = nav.step(pose, umap)

        # draw zones on frame
        if nav.cluster.is_built():
            draw_zones(annotated, nav, ipm, pose)

        # terminal log
        if frame_no % max(1, int(fps)) == 0:
            elapsed = time.time()-t_start
            dc = umap.debris_cells()
            built_str = (f"zones={nav.cluster.active_zone_count()}/"
                         f"{nav.cluster.total_zone_count()}"
                         if nav.cluster.is_built()
                         else f"waiting({len(dc)}/"
                              f"{nav.cluster.MIN_CELLS_TO_PLAN}cells)")
            print(f"[F{frame_no:05d}|{elapsed:4.1f}s] "
                  f"pose=({pose.x:+.1f},{pose.y:+.1f})  "
                  f"yolo={len(boxes)}  debris={len(dc)}  "
                  f"{built_str}  col={nav.collected}  "
                  f"cmd={nav_cmd['cmd']}"
                  + (f" Z{nav_cmd['zone_id']}" if 'zone_id' in nav_cmd else ""))
            for bb in boxes[:2]:
                d = ipm.distance_m(bb)
                if d: print(f"  {bb.label} {bb.conf:.2f} dist={d:.1f}m")
            for cell in fusion.newly_confirmed:
                ex,ey = fusion.cell_to_enu(cell)
                print(f"  *** CONFIRMED ({ex:.1f},{ey:.1f}) "
                      f"conf={cell.confidence:.2f}")

        out_frame = draw_hud(annotated, pose, nav_cmd, umap, nav,
                             ipm, boxes, len(debris_pos), frame_no)
        if writer: writer.write(out_frame)
        if show:
            cv2.imshow("Autonomous Vessel", out_frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                print("\n[PIPELINE] User quit.")
                break

    cap.release()
    if writer:
        writer.release()
        print(f"\n[OUT] Saved → {out_path}")
    if show:
        cv2.destroyAllWindows()

    elapsed = time.time()-t_start
    print(f"\n{'='*60}")
    print(f"  DONE     : {frame_no} frames  {elapsed:.1f}s")
    print(f"  Collected: {nav.collected}")
    print(f"  Zones    : {nav.cluster.total_zone_count()} total  "
          f"(done={nav.cluster.done_zone_count()})")
    print(f"{'='*60}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--video",  required=True)
    ap.add_argument("--model",  required=True)
    ap.add_argument("--conf",   type=float, default=0.35)
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--show",   action="store_true")
    ap.add_argument("--out",    default=None)
    args = ap.parse_args()
    run_pipeline(args.video, args.model, args.conf,
                 args.device, args.show, args.out)
