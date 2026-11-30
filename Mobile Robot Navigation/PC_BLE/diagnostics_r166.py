"""Read-only diagnostics. No motor command, no automatic trim generation.

All positions are odometry estimates (not ground truth). A ToF return or
overlap of an estimated circular body with a map rectangle is not a collision
measurement. Thresholds below are initial diagnostic thresholds, not safety
parameters; changing them has no effect on MCU motion.
"""
from math import hypot, isfinite
from collections import deque

EVENT_FIELDS = ("time_ms","segment","phase","kind","x_mm","y_mm","heading_deg",
                "pose_trusted","obstacle","clearance_mm","left_mm","front_mm","right_mm",
                "actual_mm","target_mm","along_mm","cross_mm","evidence",
                "mission_pauses","mission_resumes","recovery_ms")
TRACK_FIELDS = ("time_ms","segment","phase","x_mm","y_mm","heading_deg","pose_trusted",
                "nominal_mm","target_mm","encoder_mm","encoder_residual_mm",
                "along_mm","cross_mm","endpoint_error_mm","obstacle","clearance_mm",
                "left_mm","front_mm","right_mm","dynamic_owner")


def leg_geometry(arena, d, dyn=None, pose=None):
    # Route index is fixed, not a dynamic path index.
    if (dyn or {}).get("dyn_owns") or d.get("route_state")==7:
        return None
    if d.get("phase") in (7,8,9):
        return arena["start"], arena["entry"]
    i=d.get("segment",-1)
    if d.get("phase") in (18,19) and pose and arena.get("continuous_path"):
        best = None
        for a,b in zip(arena["continuous_path"], arena["continuous_path"][1:]):
            if b["leg"] != i:
                continue
            dx,dy=b["x"]-a["x"],b["y"]-a["y"]
            t=max(0,min(1,((pose["x"]-a["x"])*dx+(pose["y"]-a["y"])*dy)/(dx*dx+dy*dy)))
            gap=hypot(pose["x"]-a["x"]-t*dx,pose["y"]-a["y"]-t*dy)
            if best is None or gap<best[0]:
                best=(gap,a,b)
        if best:
            return best[1],best[2]
    w=arena["waypoints"]
    if 0<=i<len(w)-1:
        return w[i],w[i+1]
    return None


def errors(a,b,p):
    dx,dy=b["x"]-a["x"],b["y"]-a["y"]
    n=hypot(dx,dy)
    if n<=0:return None
    x,y=p["x"]-a["x"],p["y"]-a["y"]
    along=(x*dx+y*dy)/n
    cross=(-x*dy+y*dx)/n
    return dict(nominal_mm=n,along_mm=along,cross_mm=cross,
                endpoint_error_mm=hypot(p["x"]-b["x"],p["y"]-b["y"]),
                endpoint_along_error_mm=along-n)


def closest_block(arena,p):
    best=None
    for b in arena["fixed"]:
        r=b["size_mm"]/2
        dx=max(0,abs(p["x"]-b["x"])-r)
        dy=max(0,abs(p["y"]-b["y"])-r)
        clearance=hypot(dx,dy)-arena["robot_radius_mm"]
        item=(clearance,b["id"])
        if best is None or item<best:best=item
    return best or (None,"")


def tracking(arena,d,p,dyn=None):
    geometry=leg_geometry(arena,d,dyn,p)
    error=errors(*geometry,p) if geometry else {}
    gap,box=closest_block(arena,p)
    forward=d["motion_kind"]==2
    act=d["actual_mm"] if forward else None
    target=d["target_mm"] if forward else None
    return dict(time_ms=d["time_ms"],segment=d["segment"],phase=d["phase"],
                x_mm=p["x"],y_mm=p["y"],heading_deg=p["heading_deg"],
                pose_trusted=int(bool(p.get("trusted"))),nominal_mm=error.get("nominal_mm"),
                target_mm=target,encoder_mm=act,
                encoder_residual_mm=(act-target) if act is not None else None,
                along_mm=error.get("along_mm"),cross_mm=error.get("cross_mm"),
                endpoint_error_mm=error.get("endpoint_error_mm"),obstacle=box,
                clearance_mm=gap,
                **{f"{s}_mm":d[f"{s}_mm"] if d.get(f"{s}_valid") and d.get(f"{s}_online")
                   else None for s in ("left","front","right")},
                dynamic_owner=int(bool((dyn or {}).get("dyn_owns"))))


class Detector:
    def __init__(self,arena):
        self.arena=arena
        self.events=deque(maxlen=250)
        self.prev=None
        self.candidate=None
        self.count=0
        self.last_event=None
        self.track=None

    def update(self,d,p,dyn=None):
        if not d.get("run_start_ms") or not p:return []
        self.track=tr=tracking(self.arena,d,p,dyn)
        if d["route_state"] not in (2,3,4,5,6,7,8):return []
        t=d["time_ms"];out=[]
        def emit(kind,evidence,stamp=None,source=None):
            prev_pose=source or tr
            item={k:prev_pose.get(k) for k in EVENT_FIELDS}
            item.update(kind=kind,time_ms=t if stamp is None else stamp,
                        actual_mm=d["actual_mm"],target_mm=d["target_mm"],
                        evidence=evidence,mission_pauses=d.get("mission_pauses",0),
                        mission_resumes=d.get("mission_resumes",0),
                        recovery_ms=(d.get("mission_pause_end_ms",0)-d.get("mission_pause_start_ms",0)
                                     if d.get("mission_pause_end_ms",0) else None))
            self.events.append(item);out.append(item)
            return item
        old=self.prev
        count=d.get("mission_pauses",0)
        if count>(old[0] if old else 0):
            emit("range_pause" if d.get("sensor_cause") in (4,6) else "imu_pause",
                 "Chờ tia ToF mới" if d.get("sensor_cause") in (4,6) else "Mất mẫu / I2C; tọa độ tại gói quan sát, không phải tiếp điểm",
                 d.get("mission_pause_start_ms") or t)
        state=d.get("mission_recovery_state",255)
        if state in (3,4,5) and (not old or old[:2]!=(count,state)):
            emit(("range_resume" if d.get("sensor_cause") in (4,6) else "imu_resume") if state in (3,5) else "imu_failed",
                 "Phục hồi, chuyển sang A*" if state==5 else "Xác nhận phục hồi" if state==3 else "Không đủ điều kiện tiếp tục",
                 d.get("mission_pause_end_ms") or t)
        if d["route_state"]==4 and (not old or old[2]!=4):
            emit("route_abort",f"route_reason={d['route_reason']}; failure_reason={d['failure_reason']}")
        self.prev=(count,state,d["route_state"])
        # Require successive live samples during normal commanded forward motion.
        # Do not label deliberate slowdowns/settle, HOLD or recovery as collision.
        moving=(d["route_state"] in (2,7) and d["motion_state"]==2 and d["motion_kind"]==2
                and p.get("trusted") and d["target_mm"]-d["actual_mm"]>12)
        if not moving:
            self.candidate=None;self.count=0;return out
        near=[side for side in ("left","front","right")
              if tr[f"{side}_mm"] is not None and
              d.get(f"{side}_age_ms",999999)<=100 and 0<tr[f"{side}_mm"]<=60]
        wheel=[side for side in ("left","right")
               if abs(d[f"{side}_target_rpm"])>=8 and abs(d[f"{side}_rpm"])<.45*abs(d[f"{side}_target_rpm"])
               and abs(d[f"{side}_pwm"])>=120]
        overlap=tr["clearance_mm"] is not None and tr["clearance_mm"]<=0
        # Evidence categories intentionally separate geometry-only, near rays,
        # and near rays + load signature. Never claim confirmed physical impact.
        evidence=[]
        if near:evidence.append("ToF gần "+"/".join(near))
        if wheel:evidence.append("RPM hụt + PWM "+"/".join(wheel))
        if overlap:evidence.append("thân tròn ước lượng giao "+tr["obstacle"])
        if not (near or overlap or wheel):
            self.candidate=None;self.count=0;return out
        kind="suspected_contact" if (near or overlap) and wheel else "map_overlap_estimate" if overlap else "close_ray" if near else "drive_anomaly"
        key=(d["segment"],kind, tr["obstacle"] if overlap else "/".join(near or wheel))
        if self.candidate and self.candidate[0]==key and 0<t-self.candidate[1]<=500:
            self.count+=1
        else:self.count=1
        self.candidate=(key,t)
        if self.count>=2:
            prev=self.last_event
            if prev is None or prev[0]!=key or t-prev[1]>1500 or hypot(tr["x_mm"]-prev[2],tr["y_mm"]-prev[3])>40:
                emit(kind,"; ".join(evidence))
                self.last_event=(key,t,tr["x_mm"],tr["y_mm"])
        return out
