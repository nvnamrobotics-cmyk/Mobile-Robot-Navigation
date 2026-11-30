"""Create the measured R16.7 profile. No measurement = no autonomous profile.
Standard library only. Run before CubeIDE Clean/Build."""
from __future__ import annotations
import argparse, csv, json, math, re
from pathlib import Path

PC=Path(__file__).resolve().parent
ROOT=PC.parent
SIDES=("left","front","right")
NOMINAL={"left":32.0,"front":0.0,"right":-32.0}
def wrap(x):return (x+180)%360-180
def finite(v):
    v=float(v)
    if not math.isfinite(v):raise ValueError("Số đo phải hữu hạn.")
    return v
def clear_point(x,y,arena):
    r=65.0
    if not r<x<arena["width_mm"]-r or not r<y<arena["height_mm"]-r:return False
    def clear_rect(x0,y0,x1,y1):
        dx=max(x0-x,0,x-x1);dy=max(y0-y,0,y-y1)
        return dx*dx+dy*dy>r*r
    u=arena["forbidden"]
    if not clear_rect(u["x"],u["y"],u["x"]+u["w"],u["y"]+u["h"]):return False
    return all(clear_rect(b["x"]-b["size_mm"]/2,b["y"]-b["size_mm"]/2,
                          b["x"]+b["size_mm"]/2,b["y"]+b["size_mm"]/2) for b in arena["fixed"])
def reference(log,arena,boot=None):
    path=Path(log)/"waypoints.csv"
    with path.open(encoding="utf-8-sig",newline="") as f:
        w=[r for r in csv.DictReader(f) if int(r["waypoint"])==2 and int(r["status"])==3 and (boot is None or int(r["boot"])==boot)]
    if not w:raise ValueError("Log chưa có W2 PASS; dùng log hoàn thành hai quãng đầu.")
    d=w[-1];start=arena["start"]
    # Use the same boot's firmware-reported map origin when available.
    cp=Path(log)/"config.csv"
    if cp.exists():
        with cp.open(encoding="utf-8-sig",newline="") as f:
            matches=[r for r in csv.DictReader(f) if r.get("boot")==d.get("boot")]
        if matches:
            c=matches[-1];start={"x":float(c["start_x_mm"]),"y":float(c["start_y_mm"]),"heading_deg":float(c["start_heading_deg"])}
    h=math.radians(start["heading_deg"]);x=1000*finite(d["x_m"]);y=1000*finite(d["y_m"])
    return {"x_mm":start["x"]+math.cos(h)*x-math.sin(h)*y,
            "y_mm":start["y"]+math.sin(h)*x+math.cos(h)*y,
            "heading_deg":wrap(start["heading_deg"]+math.degrees(finite(d["gyro_heading_rad"])))},finite(d["actual_mm"])
def validate(profile,arena):
    if profile.get("measured") is not True:raise ValueError("Chỉ dùng profile đã xác nhận số đo thực tế.")
    raw,actual=profile["raw_w2"],profile["actual_w2"]
    for pt in (raw,actual):
        for k in ("x_mm","y_mm","heading_deg"):pt[k]=finite(pt[k])
        if not 0<=pt["x_mm"]<1800 or not 0<=pt["y_mm"]<1200:raise ValueError("Pose W2 nằm ngoài map.")
        if abs(pt["heading_deg"])>360:raise ValueError("Góc W2 nhập theo độ, trục +X = 0°.")
    if not clear_point(actual["x_mm"],actual["y_mm"],arena):raise ValueError("W2 đo được không có khoảng trống hình học 65 mm; kiểm tra lại map/robot.")
    if math.hypot(actual["x_mm"]-425,actual["y_mm"]-575)>250:raise ValueError("W2 đo lệch quá 250 mm so với map; kiểm tra gốc và hai quãng đầu.")
    od=finite(profile["encoder_test_mm"]);real=finite(profile["physical_test_mm"])
    if min(od,real)<100:raise ValueError("Đo một đoạn tiến thẳng ít nhất 100 mm.")
    scale=real/od
    if not .4<=scale<=1.5:raise ValueError("Tỉ số ngoài [0.4,1.5]; kiểm tra phép đo.")
    for side in SIDES:
        m=profile["mounts"][side]
        for k in ("forward_mm","left_mm","angle_deg"):m[k]=finite(m[k])
        if math.hypot(m["forward_mm"],m["left_mm"])>50.0:raise ValueError(f"Emitter {side} ngoài bán kính 50 mm; cần cập nhật hình học thân xe.")
        if abs(wrap(m["angle_deg"]-NOMINAL[side]))>15:raise ValueError(f"Góc lắp {side} lệch quá 15 độ với hướng nominal.")
    profile["distance_scale"]=scale
    return profile
def render_header(p):
    def fl(v):return f"{float(v):.8f}f"
    lines=["#ifndef R163_CALIBRATION_H","#define R163_CALIBRATION_H",
           "/* Generated from operator-measured profile. Rebuild after changes. */","#define R163_PROFILE_VERIFIED 1U","#define R163_MEASURED_PROFILE_VERSION 167U"]
    for prefix,pt in (("R163_W2",p["actual_w2"]),("R163_RAW_W2",p["raw_w2"])):
        for k,n in (("x_mm","X_MM"),("y_mm","Y_MM"),("heading_deg","HEADING_DEG")):
            lines.append(f"#define {prefix}_{n} {fl(pt[k])}")
    lines.append(f"#define R163_PHYSICAL_PER_ENCODER {fl(p['distance_scale'])}")
    for side in SIDES:
        for k,n in (("forward_mm","FORWARD_MM"),("left_mm","LEFT_MM"),("angle_deg","ANGLE_DEG")):
            lines.append(f"#define R163_{side.upper()}_{n} {fl(p['mounts'][side][k])}")
    return "\n".join(lines+["#endif",""])
def ask(text,default=None):
    while True:
        s=input(text+ (f" [{default:.2f}]" if default is not None else "") + ": ").strip().replace(",",".")
        try:return finite(s) if s else finite(default)
        except (ValueError,TypeError):print("Nhập một số thực (mm hoặc độ).")
def interactive(log,arena,boot=None):
    print("R16.7: nhập số đo thực tế, KHÔNG lấy tọa độ danh định làm kết quả đo.")
    print("Map gốc dưới trái, X sang phải, Y lên trên; góc CCW từ +X.")
    print("Đo tâm xe và góc ở W2 ngay sau quãng 2, trên lần chạy tham chiếu.")
    if log:raw,enc=reference(log,arena,boot);print("Raw W2 từ log:",raw,"encoder quãng 2:",enc)
    else:
        raw={k:ask("Raw W2 "+k) for k in ("x_mm","y_mm","heading_deg")};enc=None
    actual={k:ask("W2 thực đo "+k) for k in ("x_mm","y_mm","heading_deg")}
    print("Dùng cùng một quãng tiến thẳng, đo thực tâm xe ở đầu/cuối và đọc encoder.")
    encoder=ask("Encoder báo quãng đường (mm)",enc);physical=ask("Thước đo thực tế quãng đó (mm)")
    print("Emitter so với tâm: +forward là trước, +left là trái, góc CCW so với hướng tiến.")
    mounts={}
    for side in SIDES:
        mounts[side]={"forward_mm":ask(side+" forward mm"),"left_mm":ask(side+" left mm"),
                      "angle_deg":ask(side+" angle deg (kiểm tra góc đo được)",NOMINAL[side])}
    confirmed=input("Đã đo thật, xác nhận thân xe trong bán kính 50 mm, W2 và gốc lặp được? Gõ XACNHAN: ").strip()=="XACNHAN"
    return {"measured":confirmed,"raw_w2":raw,"actual_w2":actual,"encoder_test_mm":encoder,
            "physical_test_mm":physical,"mounts":mounts}
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log",type=Path,help="thư mục log có W2 PASS")
    parser.add_argument("--profile",type=Path,help="JSON số đo đã xác nhận")
    parser.add_argument("--boot",type=int,help="Chọn đúng boot của lần đo W2, nếu log có nhiều lần chạy")
    parser.add_argument("--check-only",action="store_true")
    parser.add_argument("--entry-scale",type=float,help="scale physical/encoder measured on a separate straight test; set entry command, then collect NEW W2 reference")

    a=parser.parse_args();arena=json.loads((PC/"map.json").read_text(encoding="utf-8"))
    entry=ROOT/"Inc"/"r164_entry_config.h"
    if a.entry_scale is not None:
        scale=finite(a.entry_scale)
        if not .4<=scale<=1.5:raise ValueError("Entry scale ngoài [0.4,1.5]")
        if "R163_PROFILE_VERIFIED 1U" in (ROOT/"Inc"/"r163_calibration.h").read_text(encoding="utf-8"):
            raise ValueError("Profile đã kích hoạt; dùng bản zip chưa hiệu chuẩn để thu lại W2 reference khi đổi entry.")
        value=125.0/scale
        print(f"Entry encoder command: {value:.3f} mm. Cần build/nạp và ghi log W2 mới.")
        if a.check_only:return
        entry.write_text("#ifndef R164_ENTRY_CONFIG_H\n#define R164_ENTRY_CONFIG_H\n#ifndef ROBOT_R164_ENTRY_ENCODER_MM\n#define ROBOT_R164_ENTRY_ENCODER_MM %.8ff\n#endif\n#endif\n"%value,encoding="utf-8")
        arena["entry"]["target_mm"]=value
        (PC/"map.json").write_text(json.dumps(arena,indent=2)+"\n",encoding="utf-8")
        return
    p=json.loads(a.profile.read_text(encoding="utf-8")) if a.profile else interactive(a.log,arena,a.boot)
    if a.profile and a.log:
        p["raw_w2"],_=reference(a.log,arena,a.boot)
    p=validate(p,arena)
    print(f"Physical/encoder scale = {p['distance_scale']:.5f}")
    command=float(re.search(r"#define ROBOT_R164_ENTRY_ENCODER_MM ([0-9.]+)f",entry.read_text()).group(1))
    if not 116<=command*p["distance_scale"]<=140:
        raise ValueError("Entry command không đạt 116–140 mm theo scale đo. Dùng --entry-scale trước, build/nạp và thu lại W2 reference.")

    if a.check_only:return
    header=ROOT/"Inc"/"r163_calibration.h"
    mounts={"calibrated":True,"note":"Measured by operator for R16.7",**p["mounts"]}
    # Atomic single-file replacement; the profile JSON records inputs for future runs.
    for file,content in ((header,render_header(p)),(PC/"sensor_mounts.json",json.dumps(mounts,indent=2)),
                         (PC/"calibration_r163.json",json.dumps(p,indent=2))):
        tmp=file.with_suffix(file.suffix+".tmp");tmp.write_text(content+"\n",encoding="utf-8");tmp.replace(file)
    print("Đã tạo profile thực thi. STM32CubeIDE: Project > Clean, Build, nạp ST-LINK.")
    print("Hai quãng đầu không đổi. W2 được kiểm tra lặp pose trước khi kích hoạt A*.")
if __name__=="__main__":
    try:main()
    except (OSError,ValueError,KeyError,TypeError) as exc:raise SystemExit("Hiệu chuẩn chưa được lưu: "+str(exc))
