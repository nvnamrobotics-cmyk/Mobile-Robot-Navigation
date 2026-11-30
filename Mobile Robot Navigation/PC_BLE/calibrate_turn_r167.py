"""Offline commissioning of 30/45/90 degree turns. No motor commands.
Fill turn_calibration_input.csv using externally measured signed yaw and
raw integrated gyro yaw from live.csv, both measured at settled endpoints.
Use signed, polarity-corrected encoder tick deltas over the same turn.
This reports candidate constants only; it never changes the firmware."""
import argparse
import csv
import math
import statistics
from pathlib import Path

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("csv",type=Path)
    ap.add_argument("--wheel-radius-m",type=float,default=.016)
    ap.add_argument("--left-cpr",type=float,default=2785)
    ap.add_argument("--right-cpr",type=float,default=2771)
    ap.add_argument("--gyro-scale",type=float,default=1.0)
    args=ap.parse_args()
    if not all(math.isfinite(v) and v>0 for v in (args.wheel_radius_m,args.left_cpr,args.right_cpr,args.gyro_scale)):
        raise ValueError("Invalid existing calibration")
    results={k:[] for k in (-90,-45,-30,30,45,90)}
    with args.csv.open(encoding="utf-8-sig",newline="") as f:
        for i,r in enumerate(csv.DictReader(f),2):
            if not r["physical_deg"].strip():continue
            key=int(r["command_deg"])
            p,g,l,t=(float(r[k]) for k in ("physical_deg","gyro_delta_deg","left_ticks","right_ticks"))
            if key not in results or not all(math.isfinite(v) for v in (p,g,l,t)) or p*key<=0 or p*g<=0 or abs(p-key)>10:
                raise ValueError(f"Row {i}: invalid sign/measurement")
            diff=2*math.pi*args.wheel_radius_m*(t/args.right_cpr-l/args.left_cpr)
            b=diff/math.radians(p)
            scale=args.gyro_scale*p/g
            if not .06<=b<=.14 or not .8<=scale<=1.2:
                raise ValueError(f"Row {i}: inconsistent geometry; repeat physical measurement")
            results[key].append((b,scale))
    if any(len(v)<2 for v in results.values()):
        raise ValueError("Need at least two physical measurements for each of +/-30, +/-45, +/-90 degrees (five recommended).")
    all_rows=[v for group in results.values() for v in group]
    b=statistics.median([v[0] for v in all_rows])
    scale=statistics.median([v[1] for v in all_rows])
    print("Measured commissioning summary (no automatic firmware edits):")
    for k,v in results.items():
        print(f"{k:+3} deg: n={len(v)} wheelbase={statistics.median([x[0] for x in v])*1000:.3f} mm  gyro_scale={statistics.median([x[1] for x in v]):.6f}")
    span_b=(max(x[0] for x in all_rows)-min(x[0] for x in all_rows))/b
    span_g=(max(x[1] for x in all_rows)-min(x[1] for x in all_rows))/scale
    if max(span_b,span_g)>.05:
        print("Measurements vary >5%; check wheel slip, power, MPU and timing. Do not apply a global scale.")
        return
    print(f"Candidate ROBOT_WHEEL_BASE_M={b:.6f}f; ROBOT_GYRO_SCALE={scale:.6f}f")
    print("Review measurements and repeat low-speed tests before applying; collect a NEW W2 reference after any change.")
if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,OSError) as e:raise SystemExit(str(e))
