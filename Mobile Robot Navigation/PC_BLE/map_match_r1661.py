"""Read-only fixed box ray comparison.
No automatic map/pose changes and no assertion that a ray hit a known box.
A nominal/unmeasured sensor profile is suitable only for qualitative review.
"""
import math

RAY_FIELDS = ("time_ms","segment","side","sample_age_ms","mounts_measured",
              "pose_anchored","x_mm","y_mm","heading_deg","sensor_x","sensor_y",
              "measured_mm","expected_mm","expected_block","residual_mm","classification")


def expected_box(arena, ox, oy, ux, uy, limit):
    """Nearest positive ray intersection with surveyed physical rectangles.
    The map boundary and forbidden U are not assumed to be physical returns."""
    best = None
    for box in arena["fixed"]:
        r=box["size_mm"]/2
        lo,hi=0.,limit
        for origin,unit,center in ((ox,ux,box["x"]),(oy,uy,box["y"])):
            low,high=center-r,center+r
            if abs(unit)<1e-8:
                if not low<=origin<=high:
                    lo,hi=1.,0.
                    break
            else:
                a,b=sorted(((low-origin)/unit,(high-origin)/unit))
                lo=max(lo,a);hi=min(hi,b)
        if 0<lo<=hi and (best is None or lo<best[0]):
            best=(lo,box["id"])
    return best


def compare_rays(arena,mounts,d,p,seen):
    if not p.get("trusted") or d.get("route_state") not in (2,7):
        return []
    h=math.radians(p["heading_deg"]);c=math.cos(h);s=math.sin(h)
    out=[]
    for side in ("left","front","right"):
        age=d.get(side+"_age_ms",999999)
        mm=d.get(side+"_mm",0)
        stamp=d["time_ms"]-age
        if (not d.get(side+"_valid") or not d.get(side+"_online") or age>100 or
                age<0 or mm<=0 or stamp<=seen.get(side,-1)):continue
        seen[side]=stamp
        m=mounts[side];f=m["forward_mm"];l=m["left_mm"];theta=h+math.radians(m["angle_deg"])
        ox=p["x"]+f*c-l*s;oy=p["y"]+f*s+l*c
        expect=expected_box(arena,ox,oy,math.cos(theta),math.sin(theta),arena["tof_max_mm"])
        predicted,block=expect if expect else (None,"")
        residual=mm-predicted if predicted is not None else None
        # No correspondence can be certified from a single ray.
        label=("no_surveyed_box_on_ray" if residual is None else
               "candidate_static_match" if abs(residual)<=45 else
               "short_return_or_pose_error" if residual<0 else "long_return_or_pose_error")
        if not mounts.get("calibrated") or not p.get("calibrated"):
            label="nominal_only:"+label
        out.append(dict(time_ms=d["time_ms"],segment=d["segment"],side=side,
                        sample_age_ms=age,mounts_measured=int(bool(mounts.get("calibrated"))),
                        pose_anchored=int(bool(p.get("calibrated"))),
                        x_mm=round(p["x"],2),y_mm=round(p["y"],2),heading_deg=round(p["heading_deg"],2),
                        sensor_x=round(ox,2),sensor_y=round(oy,2),measured_mm=mm,
                        expected_mm=round(predicted,2) if predicted is not None else "",
                        expected_block=block,residual_mm=round(residual,2) if residual is not None else "",
                        classification=label))
    return out
