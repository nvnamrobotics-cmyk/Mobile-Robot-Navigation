"""Offline R16.6 log review. Residuals are estimates, not automatic trim changes."""
from __future__ import annotations
import argparse
import csv
import json
import math
from pathlib import Path
from monitor_hc05 import ROUTE_REASON,MOTION_REASON,DYNAMIC_REASON,DYNAMIC_STATE, label
from web_model import transform, corrected_pose
from diagnostics_r166 import Detector, EVENT_FIELDS, TRACK_FIELDS
from map_match_r1661 import compare_rays,RAY_FIELDS

def read(folder,name):
    path=folder/(name+".csv")
    if not path.exists(): return []
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))
def num(row,key,default=0):
    try:return float(row[key])
    except (KeyError,ValueError,TypeError):return default
def iv(row,key):return int(num(row,key))
def pose(row,anchor):
    return transform(num(row,"x_m"),num(row,"y_m"),num(row,"heading_rad"),anchor)
def write_csv(path,rows,fields):
    with path.open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
def analyze(folder,out):
    source=Path(__file__).parent
    amap=folder/"map_snapshot.json";ms=folder/"sensor_mounts_snapshot.json"
    arena=json.loads((amap if amap.exists() else source/"map.json").read_text(encoding="utf-8"))
    mounts=json.loads((ms if ms.exists() else source/"sensor_mounts.json").read_text(encoding="utf-8"))
    wps=arena["waypoints"]
    live=read(folder,"live");way=read(folder,"waypoints");config=read(folder,"config");dyn=read(folder,"dynamic")
    if not live:raise ValueError("live.csv không có mẫu")
    groups={}
    for r in live:
        key=iv(r,"boot"),iv(r,"run_start_ms")
        if key[1]:groups.setdefault(key,[]).append(r)
    if not groups:raise ValueError("Không có RUN được ghi nhận")
    output=[];dynamic_legs=[];stops=[];sensors=[];events=[];tracks=[];ray_review=[];faults=[];corrections=[]
    for (boot,run), rows in groups.items():
        rows.sort(key=lambda r:iv(r,"time_ms"))
        drows=sorted([r for r in dyn if (iv(r,"boot"),iv(r,"run_start_ms"))==(boot,run)],key=lambda r:iv(r,"time_ms"))
        cw=[r for r in config if iv(r,"boot")==boot]
        anchor=dict(arena["start"])
        if cw:
            anchor={"x":num(cw[-1],"start_x_mm",anchor["x"]),"y":num(cw[-1],"start_y_mm",anchor["y"]),
                    "heading_deg":num(cw[-1],"start_heading_deg",anchor["heading_deg"])}
        takeover=next((iv(r,"time_ms") for r in drows if iv(r,"dyn_owns")),None)
        # Preserve only genuine fixed waypoint pass records.
        seen=set()
        for r in way:
            if (iv(r,"boot"),iv(r,"run_start_ms"))!=(boot,run):continue
            k=iv(r,"waypoint")
            if not 1<=k<len(wps) or k in seen:continue
            seen.add(k);wp=wps[k]
            p=transform(num(r,"x_m"),num(r,"y_m"),num(r,"gyro_heading_rad"),anchor)
            a,b=wps[k-1],wp;dx=b["x"]-a["x"];dy=b["y"]-a["y"];length=math.hypot(dx,dy)
            ex=p["x"]-b["x"];ey=p["y"]-b["y"]
            output.append(dict(boot=boot,run=run,segment=k,nominal_mm=round(length,2),target_mm=num(r,"target_mm"),
                actual_mm=num(r,"actual_mm"),encoder_residual_mm=round(num(r,"actual_mm")-num(r,"target_mm"),2),
                map_x=round(p["x"],2),map_y=round(p["y"],2),map_error_mm=round(math.hypot(ex,ey),2),
                along_error_mm=round((ex*dx+ey*dy)/length,2),cross_error_mm=round((-ex*dy+ey*dx)/length,2),
                target_turn_deg=num(r,"commanded_turn_deg"),actual_turn_deg=num(r,"actual_turn_deg"),
                ticks_left=iv(r,"left_ticks"),ticks_right=iv(r,"right_ticks"),duration_ms=iv(r,"duration_ms"),
                assessment="Pose odometry only; verify on physical map"))
        seen=set()
        for r in drows:
            k=(iv(r,"last_leg_serial"),iv(r,"last_leg_index"),iv(r,"local_step_serial"))
            if not k[1] or k in seen:continue
            seen.add(k)
            dynamic_legs.append(dict(boot=boot,run=run,plan=k[0],leg=k[1],local_step=k[2],time_ms=iv(r,"time_ms"),
             target_mm=num(r,"last_target_mm"),actual_mm=num(r,"last_actual_mm"),
             encoder_residual_mm=round(num(r,"last_actual_mm")-num(r,"last_target_mm"),2),
             pose_error_mm=num(r,"last_pose_error"),target_turn_deg=num(r,"last_target_deg"),
             actual_turn_deg=num(r,"last_actual_deg"),left_ticks=iv(r,"last_left"),right_ticks=iv(r,"last_right")))
        # Capture every transition into HOLD/ABORT and terminal route reason (not every repeated sample).
        prior=None
        detector=Detector(arena)
        j=0;active_dyn={};ray_seen={};last_fault=None;last_mask=0
        for r in rows:
            t=iv(r,"time_ms")
            while j<len(drows) and iv(drows[j],"time_ms")<=t:active_dyn=drows[j];j+=1
            # Use only fields actually present in the log, legacy-compatible.
            from monitor_hc05 import LIVE_FIELDS,LIVE_EXTRA_DEFAULTS
            live_d={name:(num(r,name,LIVE_EXTRA_DEFAULTS.get(name,0)) if fmt=="f"
                          else int(num(r,name,LIVE_EXTRA_DEFAULTS.get(name,0))))
                    for name,fmt in LIVE_FIELDS}
            profile={k:num(active_dyn,k) for k in ("anchor_active","anchor_raw_x","anchor_raw_y","anchor_raw_heading","anchor_map_x","anchor_map_y","anchor_map_heading","distance_scale","dyn_owns")}
            p=corrected_pose(pose(r,anchor),profile if iv(r,"segment")>=2 else None)
            p["trusted"]=bool(iv(r,"gyro_trusted") and iv(r,"sensor_state")==7 and not iv(r,"gyro_quality_fault") and iv(r,"gyro_age_ms")<=100)
            for ray in compare_rays(arena,mounts,live_d,p,ray_seen):
                ray_review.append(dict(boot=boot,run=run,**ray))
            fault_time=iv(r,"sensor_fault_time_ms")
            if fault_time and fault_time!=last_fault and iv(r,"sensor_cause")!=1:
                last_fault=fault_time
                error=iv(r,"i2c_error");lines=iv(r,"i2c_lines")
                name=("SCL_LOW_OR_BOTH" if not lines&1 else "SDA_LOW" if not lines&2 else
                      "WRONG_START" if error&0x200 else "TIMEOUT" if error&32 else
                      "NACK" if error&4 else "OTHER")
                if iv(r,"sensor_cause")==6:name="RANGE_STALE"
                faults.append(dict(boot=boot,run=run,fault_time_ms=fault_time,segment=iv(r,"segment"),
                    route_state=iv(r,"route_state"),sensor_cause=iv(r,"sensor_cause"),i2c_error=error,i2c_lines=lines,fault_class=name,
                    mission_pauses=iv(r,"mission_pauses"),mission_resumes=iv(r,"mission_resumes"),
                    fast_attempts=iv(r,"fast_attempts"),fast_successes=iv(r,"fast_successes"),fast_fallbacks=iv(r,"fast_fallbacks")))
            mask=iv(r,"pose_corrected_mask")
            if mask!=last_mask:
                corrections.append(dict(boot=boot,run=run,time_ms=t,segment=iv(r,"segment"),mask=mask,
                    delta_mm=num(r,"pose_delta_mm"),delta_deg=num(r,"pose_delta_deg"),
                    target_mm=num(r,"planned_mm"),target_heading=num(r,"planned_heading_deg")))
                last_mask=mask
            for event in detector.update(live_d,p,profile):
                events.append(dict(boot=boot,run=run,**event))
            if detector.track:tracks.append(dict(boot=boot,run=run,**detector.track))
            key=(iv(r,"motion_state"),iv(r,"route_state"),iv(r,"motion_reason"),iv(r,"hold_count"),iv(r,"route_reason"))
            if key!=prior and (iv(r,"motion_state") in (4,5,6) or iv(r,"route_state") in (4,5)):
                raw=pose(r,anchor)
                profile={k:num(active_dyn,k) for k in ("anchor_active","anchor_raw_x","anchor_raw_y","anchor_raw_heading","anchor_map_x","anchor_map_y","anchor_map_heading","distance_scale")}
                p=corrected_pose(raw,profile if iv(r,"segment")>=2 else None)
                stops.append(dict(boot=boot,run=run,time_ms=t,mode="dynamic" if takeover is not None and t>=takeover else "fixed",
                 fixed_segment=iv(r,"segment")+1,phase=iv(r,"phase"),plan=iv(active_dyn,"plan_serial"),path_index=iv(active_dyn,"path_index"),
                 x_mm=round(p["x"],2),y_mm=round(p["y"],2),raw_x_mm=round(raw["x"],2),raw_y_mm=round(raw["y"],2),
                 calibrated=int(p["calibrated"]),zone=iv(active_dyn,"zone"),trigger=iv(active_dyn,"trigger"),
                 nav_max_ms=iv(active_dyn,"max_update_ms"),flow=iv(active_dyn,"flow"),rolling_extensions=iv(active_dyn,"rolling_extensions"),
                 exit_replans=iv(active_dyn,"exit_replans"),exit_goal_x=num(active_dyn,"goal_x"),exit_blocked_mask=iv(active_dyn,"exit_blocked_mask"),route_reason=label(ROUTE_REASON,iv(r,"route_reason")),
                 motion_reason=label(MOTION_REASON,iv(r,"failure_reason") if iv(r,"route_state")==4 else iv(r,"motion_reason")),
                 dynamic_reason=label(DYNAMIC_REASON,iv(active_dyn,"dyn_reason")) if active_dyn else "N/A",
                 motion_state=iv(r,"motion_state"),actual_mm=num(r,"actual_mm"),target_mm=num(r,"target_mm"),
                 front_mm=iv(r,"front_mm"),front_valid=iv(r,"front_valid"),front_age_ms=iv(r,"front_age_ms"),
                 left_mm=iv(r,"left_mm"),right_mm=iv(r,"right_mm"),gyro_age_ms=iv(r,"gyro_age_ms"),
                 sensor_state=iv(r,"sensor_state"),sensor_cause=iv(r,"sensor_cause"),i2c_error=iv(r,"i2c_error")))
            prior=key
        for seg in sorted({iv(r,"segment") for r in rows}):
            rr=[r for r in rows if iv(r,"segment")==seg]
            for side in ("left","front","right"):
                valid=[num(r,side+"_mm") for r in rr if iv(r,side+"_valid")]
                sensors.append(dict(boot=boot,run=run,fixed_segment=seg+1,side=side,
                  samples=len(rr),valid=len(valid),min_mm=min(valid) if valid else "",
                  max_age_ms=max(iv(r,side+"_age_ms") for r in rr),
                  offline_samples=sum(not iv(r,side+"_online") for r in rr),
                  max_gyro_age_ms=max(iv(r,"gyro_age_ms") for r in rr),
                  max_control_gap_ms=max(iv(r,"control_gap_ms") for r in rr)))
    out.mkdir(parents=True,exist_ok=True)
    for name,data,fields in (
        ("fixed_waypoint_review",output,"boot run segment nominal_mm target_mm actual_mm encoder_residual_mm map_x map_y map_error_mm along_error_mm cross_error_mm target_turn_deg actual_turn_deg ticks_left ticks_right duration_ms assessment"),
        ("dynamic_leg_review",dynamic_legs,"boot run plan leg local_step time_ms target_mm actual_mm encoder_residual_mm pose_error_mm target_turn_deg actual_turn_deg left_ticks right_ticks"),
        ("stop_review",stops,"boot run time_ms mode fixed_segment phase plan path_index x_mm y_mm raw_x_mm raw_y_mm calibrated zone trigger nav_max_ms flow rolling_extensions exit_replans exit_goal_x exit_blocked_mask route_reason motion_reason dynamic_reason motion_state actual_mm target_mm front_mm front_valid front_age_ms left_mm right_mm gyro_age_ms sensor_state sensor_cause i2c_error"),
        ("sensor_review",sensors,"boot run fixed_segment side samples valid min_mm max_age_ms offline_samples max_gyro_age_ms max_control_gap_ms")):
        write_csv(out/(name+".csv"),data,fields.split())
    write_csv(out/"event_review.csv",events,["boot","run",*EVENT_FIELDS])
    write_csv(out/"tracking_review.csv",tracks,["boot","run",*TRACK_FIELDS])
    write_csv(out/"map_ray_review.csv",ray_review,["boot","run",*RAY_FIELDS])
    write_csv(out/"i2c_fault_review.csv",faults,"boot run fault_time_ms segment route_state sensor_cause i2c_error i2c_lines fault_class mission_pauses mission_resumes fast_attempts fast_successes fast_fallbacks".split())
    write_csv(out/"pose_correction_review.csv",corrections,"boot run time_ms segment mask delta_mm delta_deg target_mm target_heading".split())
    print(f"{len(events)} su kien nghi van / phuc hoi (khong khang dinh va cham).")
    print(f"{len(groups)} RUN; {len(output)} waypoint co dinh PASS; {len(dynamic_legs)} chang dong; {len(stops)} su kien dung.")
    print("Sai so pose tu odometry, khong phai ground truth. Khong tu dong sua trim.")
    print(out.resolve())
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("folder",type=Path);p.add_argument("--out",type=Path)
    a=p.parse_args();analyze(a.folder,a.out or a.folder/"analysis")
