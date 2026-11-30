"""Read-only R16.1 visualisation model, in arena millimetres.

The MCU's local +X points forward at boot and +Y points left.
No occupancy cell or MCU state is modified by this model.
"""
from collections import deque
import math
import time
from diagnostics_r166 import Detector, errors
from monitor_hc05 import (ROUTE, MOTION, PHASE, NAV, SENSOR_STATE, SENSOR_CAUSE,
                          QUALITY_FAULT, ROUTE_REASON, MOTION_REASON, START, label,
                          live_detail,DYNAMIC_STATE,DYNAMIC_REASON)

SIDES = ("left", "front", "right")


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def transform(x_m, y_m, heading_rad, anchor):
    angle = math.radians(anchor["heading_deg"])
    c, s = math.cos(angle), math.sin(angle)
    return {"x": anchor["x"] + 1000 * (c*x_m - s*y_m),
            "y": anchor["y"] + 1000 * (s*x_m + c*y_m),
            "heading_deg": (math.degrees(heading_rad)+anchor["heading_deg"]+180)%360-180}


def corrected_pose(pose, dyn):
    p=dict(pose)
    p["calibrated"]=False
    if dyn and dyn.get("anchor_active"):
        delta=math.radians(dyn["anchor_map_heading"]-dyn["anchor_raw_heading"])
        scale=dyn["distance_scale"]
        dx=(p["x"]-dyn["anchor_raw_x"])*scale
        dy=(p["y"]-dyn["anchor_raw_y"])*scale
        p["x"]=dyn["anchor_map_x"]+math.cos(delta)*dx-math.sin(delta)*dy
        p["y"]=dyn["anchor_map_y"]+math.sin(delta)*dx+math.cos(delta)*dy
        p["heading_deg"]=(p["heading_deg"]+math.degrees(delta)+180)%360-180
        p["calibrated"]=True
    return p


def project_ray(pose, mm, mount):
    theta = math.radians(pose["heading_deg"])
    c, s = math.cos(theta), math.sin(theta)
    x = pose["x"] + c*mount["forward_mm"] - s*mount["left_mm"]
    y = pose["y"] + s*mount["forward_mm"] + c*mount["left_mm"]
    angle = theta + math.radians(mount["angle_deg"])
    return [x, y, x+mm*math.cos(angle), y+mm*math.sin(angle)]


def interpolate_pose(a, b, t):
    if a["t"] == b["t"]:
        return a.copy()
    q = (t-a["t"])/(b["t"]-a["t"])
    delta = (b["heading_deg"]-a["heading_deg"]+180)%360-180
    return {"t": t, "x": a["x"]+q*(b["x"]-a["x"]),
            "y": a["y"]+q*(b["y"]-a["y"]),
            "heading_deg": (a["heading_deg"]+q*delta+180)%360-180,
            "trusted": a["trusted"] and b["trusted"]}


class Model:
    def __init__(self, arena, mounts, mode="live"):
        self.arena, self.mounts, self.mode = arena, mounts, mode
        self.anchor = dict(arena["start"])
        self.generation = 0
        self.live = None
        self.config = {}
        self.last_live_at = None
        self.last_sequence = None
        self.last_live_seq = None
        self.reset_candidate = None
        self.run = None
        self.history = deque(maxlen=40)
        self.trail = deque(maxlen=5000)
        self.observations = deque(maxlen=1800)
        self.last_ray_keys = {}
        self.rays = {}
        self.waypoints = {}
        self.dynamic = None
        self.pending_waypoints = {}
        self.detector = Detector(arena)
        self.new_events = []
        self.mismatch = set()
        self.config_seen = False
        self.received = 0
        self.skipped = 0
        self.missing = 0
        self.connection = "waiting"
        self.message = "Đang chờ dữ liệu xe"
        self.revision = 0

    def set_connection(self, status, message=""):
        self.connection, self.message = status, message
        self.revision += 1

    def _clear_run(self):
        self.history.clear()
        self.trail.clear()
        self.observations.clear()
        self.last_ray_keys.clear()
        self.rays.clear()
        self.waypoints.clear()
        self.dynamic = None
        self.pending_waypoints.clear()
        self.detector = Detector(self.arena)
        self.new_events = []

    def _reset(self):
        self.generation += 1
        self._clear_run()
        self.live = None
        self.run = None
        self.last_live_seq = None
        self.last_sequence = None
        self.config = {}
        self.config_seen = False
        self.anchor = dict(self.arena["start"])
        self.mismatch.clear()
        self.reset_candidate = None

    def _sequence(self, seq):
        if self.last_sequence is None:
            self.last_sequence = seq
            return
        delta = (seq-self.last_sequence)&0xffffffff
        if 0 < delta < 0x80000000:
            self.missing += delta-1
            self.last_sequence = seq

    def _config(self, d):
        # Map source is the attached firmware. Do not claim other firmware
        # uses identical geometry merely because it speaks RBT5.
        self.config = d
        self.config_seen = True
        fields = {"start_x_mm": self.arena["start"]["x"],
                  "start_y_mm": self.arena["start"]["y"],
                  "start_heading_deg": self.arena["start"]["heading_deg"],
                  "cell_mm": self.arena["cell_mm"],
                  "max_segments": self.arena["max_segments"]}
        for key, val in fields.items():
            if d.get(key) != val:
                self.mismatch.add(f"{key}: xe={d.get(key)}, map={val}")
        new_anchor = {"x": d["start_x_mm"], "y": d["start_y_mm"],
                      "heading_deg": d["start_heading_deg"]}
        if new_anchor != self.anchor:
            self._clear_run()
            self.anchor = new_anchor

    def _leg_match(self, segment, distance, heading):
        if not (0 <= segment < len(self.arena["legs"])):
            self.mismatch.add("Chỉ số đoạn không có trong bản đồ")
            return
        leg = self.arena["legs"][segment]
        if finite(distance) and finite(heading):
            angle_diff = abs((heading-leg["heading_deg"]+180)%360-180)
            # Adaptive targets are intentional only if the MCU marks this
            # specific leg and the deltas are within the documented bounds.
            mask=(self.live or {}).get("pose_corrected_mask",0)
            adapted=(mask&(1<<segment) and abs(distance-leg["target_mm"])<=25.1 and angle_diff<=6.1)
            if adapted:self.mismatch.discard(f"W{segment}→W{segment+1}: mục tiêu xe khác bản xuất")
            if not adapted and (abs(distance-leg["target_mm"])>0.2 or angle_diff>0.2):
                self.mismatch.add(f"W{segment}→W{segment+1}: mục tiêu xe khác bản xuất")

    def _pose_at(self, t):
        # The measurement age is from the MCU; interpolation is a display
        # approximation only. Never bridge a long telemetry loss.
        hist = self.history
        if not hist:
            return None
        if t == hist[-1]["t"]:
            return hist[-1] if hist[-1]["trusted"] else None
        for a, b in zip(hist, list(hist)[1:]):
            if a["t"] <= t <= b["t"] and b["t"]-a["t"] <= 500:
                p = interpolate_pose(a,b,t)
                return p if p["trusted"] else None
        if 0 <= hist[-1]["t"]-t <= 40 and hist[-1]["trusted"]:
            return hist[-1]
        return None

    def _update_rays(self, d):
        self.rays = {}
        if not self.history or not self.history[-1]["trusted"]:
            return
        period = self.config.get("tof_stale_ms", self.arena["tof_stale_ms"])
        max_mm = self.config.get("tof_max_mm", self.arena["tof_max_mm"])
        for side in SIDES:
            mm, age = d[f"{side}_mm"], d[f"{side}_age_ms"]
            if not (d[f"{side}_valid"] and d[f"{side}_online"] and
                    0 < mm <= max_mm and 0 <= age <= period):
                continue
            t = d["time_ms"]-age
            p = self._pose_at(t)
            if p is None:
                continue
            coords = project_ray(p,mm,self.mounts[side])
            ray = {"side":side,"coords":coords,"mm":mm,"age_ms":age,
                   "time_ms":t}
            self.rays[side] = ray
            # Keep measured endpoints distinct from planner occupancy.
            # Do not double count the same last-good measurement.
            if (d["route_state"] == 2 and t >= d["run_start_ms"] and
                    t > self.last_ray_keys.get(side,-1)):
                self.last_ray_keys[side] = t
                self.observations.append({"x":coords[2],"y":coords[3],
                                          "side":side,"t":t})

    def _waypoint(self, d):
        i = d["waypoint"]
        if not (1 <= i <= len(self.arena["legs"])):
            return
        w = self.arena["waypoints"][i]
        if (d["end_grid_x"],d["end_grid_y"]) != (w["gx"],w["gy"]):
            self.mismatch.add(f"W{i}: ô lưới trong gói khác bản đồ")
        self._leg_match(i-1,d["target_mm"],d["target_heading_deg"])
        item = dict(d)
        if all(finite(d[k]) for k in ("x_m","y_m","gyro_heading_rad")):
            item["pose"] = transform(d["x_m"],d["y_m"],d["gyro_heading_rad"],self.anchor)
            item["pose"] = corrected_pose(item["pose"],self.dynamic if i>2 else None)
            item["error"] = errors(self.arena["waypoints"][i-1],w,item["pose"])
        self.waypoints[i] = item

    def ingest(self, kind, sequence, d):
        """Accept decoded frames; false means duplicate/out-of-order live."""
        if kind == 1:
            t, run = d["time_ms"], d["run_start_ms"]
            if self.live is not None:
                old_t = self.live["time_ms"]
                if t <= old_t:
                    # Waypoint replay timestamps are intentionally old; only
                    # live time can establish a new MCU boot. Require two
                    # increasing low-time frames, not a single late packet.
                    if old_t-t>1000 and (run!=self.run or run==0):
                        c = self.reset_candidate
                        if c and c[0]<t< c[0]+3000 and c[1]==run:
                            self._reset()
                        else:
                            self.reset_candidate = (t,run)
                            self.skipped += 1
                            return False
                    else:
                        self.skipped += 1
                        return False
                else:
                    self.reset_candidate = None
            self._sequence(sequence)
            if self.run != run:
                pending = self.pending_waypoints.get(run,{})
                self._clear_run()
                self.run = run
                for wp in pending.values():
                    self._waypoint(wp)
            self.live = d
            self.last_live_seq = sequence
            self.last_live_at = time.monotonic()
            self.connection = "receiving" if self.mode=="live" else "replay"
            self.message = "Đang nhận gói BLE" if self.mode=="live" else "Phát lại CSV — không phải xe trực tiếp"
            if d["route_valid"] and (d["phase"]<7 or d["phase"] in (16,17,18)):
                self._leg_match(d["segment"], d["planned_mm"],d["planned_heading_deg"])
            if all(finite(d[k]) for k in ("x_m","y_m","heading_rad")):
                pose = corrected_pose(transform(d["x_m"],d["y_m"],d["heading_rad"],self.anchor),self.dynamic if d["segment"]>=2 else None)
                pose["t"] = t
                pose["trusted"] = bool(d["gyro_trusted"] and d["sensor_state"]==7 and
                                       d["gyro_quality_fault"]==0 and
                                       d["gyro_age_ms"]<=self.config.get("gyro_age_limit_ms",100) and
                                       d["route_state"] in (1,2,3,6,7,8))
                self.history.append(pose)
                if run and d["route_state"] in (2,3,4,5,6,7,8):
                    self.trail.append(pose)
                self._update_rays(d)
                self.new_events = self.detector.update(d,pose,self.dynamic)
            else:
                self.rays = {}
                self.new_events = []
            self.received += 1
        elif kind == 3:
            # A config can precede the first live packet. A replayed old
            # configuration is safe to use for schema checks, not reset.
            if self.live and d["time_ms"]+1000 < self.live["time_ms"]:
                return False
            self._sequence(sequence)
            self._config(d)
        elif kind == 2:
            self._sequence(sequence)
            run = d["run_start_ms"]
            if run!=self.run:
                if self.run is None or self.run==0:
                    self.pending_waypoints.setdefault(run,{})[d["waypoint"]] = d
                else:
                    return False
            else:
                if self.waypoints.get(d["waypoint"],{}).get("time_ms")==d["time_ms"]:
                    return False
                self._waypoint(d)
        elif kind == 4:
            self._sequence(sequence)
            if self.run is None or self.run!=d["run_start_ms"]: return False
            if self.dynamic and d["time_ms"]<=self.dynamic["time_ms"]:return False
            path=[]
            for k in range(min(d["path_count"],16)):
                v=d[f"cell{k}"];x=v&255;y=(v>>8)&255
                if x>=36 or y>=24:return False
                path.append({"x":(x+.5)*50,"y":(23.5-y)*50})
            if d.get("anchor_active") and not (self.dynamic or {}).get("anchor_active"):
                self.history.clear(); self.rays.clear(); self.last_ray_keys.clear()
            self.dynamic={**d,"path":path,
                "hits":[{"x":d[f"hit{k}_x"],"y":d[f"hit{k}_y"],"side":d[f"hit{k}_side"]} for k in range(min(d["hit_count"],4))],
                "state_name":label(DYNAMIC_STATE,d["dyn_state"]),"reason_name":label(DYNAMIC_REASON,d["dyn_reason"])}
        else:
            return False
        self.revision += 1
        return True

    def snapshot(self):
        d = self.live
        age = None if self.last_live_at is None else time.monotonic()-self.last_live_at
        stale = (self.mode=="live" and
                 (age is None or age>1.2 or self.connection!="receiving"))
        pose = self.history[-1] if self.history and d and self.history[-1]["t"]==d["time_ms"] else None
        status = {} if not d else {
            "route":label(ROUTE,d["route_state"]),"motion":label(MOTION,d["motion_state"]),
            "phase":label(PHASE,d["phase"]),"nav":label(NAV,d["nav_state"]),
            "sensor":label(SENSOR_STATE,d["sensor_state"]),
            "cause":label(SENSOR_CAUSE,d["sensor_cause"]),
            "quality":label(QUALITY_FAULT,d["gyro_quality_fault"]),
            "route_reason":label(ROUTE_REASON,d["route_reason"]),
            "failure":label(MOTION_REASON,d["failure_reason"]),
            "start":label(START,d["start_state"]), "detail":live_detail(d)}
        return {"mode":self.mode,"connection":self.connection,"message":self.message,
                "stale":stale,"age_s":age,"generation":self.generation,"run":self.run,
                "revision":self.revision,"received":self.received,"skipped":self.skipped,
                "missing":self.missing,"config_seen":self.config_seen,"config":self.config,
                "mismatch":sorted(self.mismatch),"anchor":self.anchor,"live":d,"status":status,
                "dynamic":self.dynamic,"pose":pose,"trail":list(self.trail),"rays":list(self.rays.values()) if not stale else [],
                "observations":list(self.observations),"waypoints":list(self.waypoints.values()),
                "events":list(self.detector.events),"tracking":self.detector.track,
                "mounts_calibrated":bool(self.mounts["calibrated"])}
