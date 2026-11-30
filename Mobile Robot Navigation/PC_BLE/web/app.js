"use strict";
const $ = id => document.getElementById(id);
const canvas = $("mapCanvas"), ctx = canvas.getContext("2d");
const layers = Object.fromEntries([...document.querySelectorAll("[data-layer]")].map(e=>[e.dataset.layer,e.checked]));
let arena=null, state=null, socket=null, reconnectTimer=null, browserDown=false,lastWsAt=0;
const sides=["left","front","right"];
const colors={left:"#079987",front:"#4b73e8",right:"#a16bc3"};
const num=(x,n=0)=>Number.isFinite(x)?x.toFixed(n):"—";
const age=x=>Number.isFinite(x)&&x!==4294967295?x+" ms":"—";
const put=(id,value)=>{$(id).textContent=value;};
const clamp=(x,min,max)=>Math.min(max,Math.max(min,x));

function badge(id,text,type=""){const e=$(id);e.textContent=text;e.className="pill "+type;}
function drawMap(){
  const rect=canvas.getBoundingClientRect();
  if(!rect.width||!rect.height)return;
  const dpr=Math.min(window.devicePixelRatio||1,2);
  const W=rect.width,H=rect.height;
  if(canvas.width!==Math.round(W*dpr)||canvas.height!==Math.round(H*dpr)){
    canvas.width=Math.round(W*dpr);canvas.height=Math.round(H*dpr);
  }
  ctx.setTransform(dpr,0,0,dpr,0,0);
  ctx.clearRect(0,0,W,H);ctx.fillStyle="#f8fafc";ctx.fillRect(0,0,W,H);
  if(!arena){ctx.fillStyle="#53677d";ctx.font="14px Segoe UI";ctx.fillText("Đang tải bản đồ...",20,30);return;}
  const pad=W<550?27:37;
  const apron=arena.entry?Math.max(110,-(arena.finish?.y??0)+(arena.robot_radius_mm??50)):0;
  const s=Math.min((W-2*pad)/arena.width_mm,(H-2*pad-8)/(arena.height_mm+apron));
  const ox=(W-arena.width_mm*s)/2, bottom=(H+arena.height_mm*s-apron*s)/2-2;
  const X=x=>ox+x*s,Y=y=>bottom-y*s;
  const bounds={x:ox,y:Y(arena.height_mm),w:arena.width_mm*s,h:arena.height_mm*s};
  const box=(x,y,w,h)=>[X(x),Y(y+h),w*s,h*s];
  const line=(a,b,color,width=1,dash=[])=>{
    ctx.beginPath();ctx.moveTo(X(a.x),Y(a.y));ctx.lineTo(X(b.x),Y(b.y));
    ctx.lineWidth=width;ctx.strokeStyle=color;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);
  };
  const dot=(x,y,r,fill,stroke=null)=>{
    ctx.beginPath();ctx.arc(X(x),Y(y),r,0,Math.PI*2);
    if(fill){ctx.fillStyle=fill;ctx.fill();}if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=1.5;ctx.stroke();}
  };
  ctx.fillStyle="#fff";ctx.fillRect(bounds.x,bounds.y,bounds.w,bounds.h);
  if(layers.clearance){
    ctx.fillStyle="#e1e8f0";
    for(let y=0;y<arena.grid_h;y++)for(let x=0;x<arena.grid_w;x++){
      if(arena.grid[y][x]===1)ctx.fillRect(...box(x*arena.cell_mm,(arena.grid_h-y-1)*arena.cell_mm,arena.cell_mm,arena.cell_mm));
      else if(arena.grid[y][x]===2){ctx.fillStyle="#f5e8cc";ctx.fillRect(...box(x*arena.cell_mm,(arena.grid_h-y-1)*arena.cell_mm,arena.cell_mm,arena.cell_mm));ctx.fillStyle="#e1e8f0";}
    }
  }
  if(layers.grid){
    for(let x=0;x<=arena.width_mm;x+=arena.cell_mm)line({x,y:0},{x,y:arena.height_mm},x%200===0?"#c5d1dc":"#e6ebf0",x%200===0?.9:.5);
    for(let y=0;y<=arena.height_mm;y+=arena.cell_mm)line({x:0,y},{x:arena.width_mm,y},y%200===0?"#c5d1dc":"#e6ebf0",y%200===0?.9:.5);
  }
  const f=arena.forbidden;
  ctx.fillStyle="#f8e3e0";ctx.fillRect(...box(f.x,f.y,f.w,f.h));
  ctx.save();ctx.beginPath();ctx.rect(...box(f.x,f.y,f.w,f.h));ctx.clip();
  ctx.strokeStyle="#e3b4ae";ctx.lineWidth=1;
  for(let x=-f.h;x<f.w+f.h;x+=35)line({x:f.x+x,y:f.y},{x:f.x+x+f.h,y:f.y+f.h},"#e3b4ae",.8);
  ctx.restore();
  ctx.strokeStyle="#c78b84";ctx.lineWidth=1.2;ctx.strokeRect(...box(f.x,f.y,f.w,f.h));
  ctx.font="bold "+(W<550?10:12)+"px Segoe UI";ctx.fillStyle="#a8675f";ctx.textAlign="center";
  ctx.fillText("VÙNG CẤM U",X(f.x+f.w/2),Y(f.y+f.h/2)-3);
  ctx.font="10px Segoe UI";ctx.fillText("Không lập đường",X(f.x+f.w/2),Y(f.y+f.h/2)+12);
  for(const b of arena.fixed){
    ctx.fillStyle="#31465b";ctx.fillRect(...box(b.x-b.size_mm/2,b.y-b.size_mm/2,b.size_mm,b.size_mm));
    if(s*b.size_mm>14){ctx.font="bold "+(s*b.size_mm<25?9:11)+"px Segoe UI";ctx.fillStyle="#fff";ctx.fillText(b.id,X(b.x),Y(b.y)+3);}
  }
  const live=state?.live, pose=state?.pose, last=live?.last_wp??-1;
  const active=live?.route_state===2&&(live.phase<7||live.phase===18)&&!state?.dynamic?.dyn_owns?live.segment:-1;
  if(layers.plan&&arena.entry&&arena.finish){
    if(!arena.continuous_path)line(arena.start,arena.entry,"#d97706",2.2,[4,3]);
    dot(arena.start.x,arena.start.y,4,"#d97706");
    ctx.font="bold 10px Segoe UI";ctx.fillStyle="#b36a08";ctx.fillText("S",X(arena.start.x)+7,Y(arena.start.y)+10);
    const goalX=state?.dynamic?.dyn_owns&&state.dynamic.goal_x>=1275&&state.dynamic.goal_x<=1725
      ?state.dynamic.goal_x:arena.finish.x;
    if(!arena.continuous_path||state?.dynamic?.dyn_owns)line({x:goalX,y:arena.staging.y},{x:goalX,y:arena.finish.y},"#11836d",2.2,[4,3]);
    dot(goalX,arena.finish.y,4,"#11836d");
    ctx.fillStyle="#11836d";ctx.fillText("ĐÍCH",X(goalX)+7,Y(arena.finish.y)+10);
  }
  ctx.save();ctx.beginPath();ctx.rect(bounds.x,bounds.y,bounds.w,bounds.h+apron*s);ctx.clip();
  if(layers.plan){
    const course=arena.continuous_path||arena.waypoints;
    for(let i=0;i<course.length-1;i++){
      const a=course[i],b=course[i+1],leg=b.leg??i;
      line(a,b,leg===active?"#1758cc":leg<last?"#72a6e9":"#6c91cb",leg===active?3:2,leg<last?[]:[7,4]);
    }
  }
  if(layers.plan&&state?.dynamic){
    const dy=state.dynamic;
    const hitSize=arena.random_obstacle_size_mm??200;
    for(const h of dy.hits){
      ctx.fillStyle="rgba(208,55,92,.14)";ctx.fillRect(...box(h.x-hitSize/2,h.y-hitSize/2,hitSize,hitSize));
      dot(h.x,h.y,5,"#cf365c","#fff");
    }
    const lineColor=dy.dyn_owns?"#007d65":"#a04c99";
    let prev={x:dy.plan_x,y:dy.plan_y};
    for(const p of dy.path){line(prev,p,lineColor,2.8,[5,4]);dot(p.x,p.y,3,lineColor,"#fff");prev=p;}
  }
  if(layers.points&&state){
    ctx.globalAlpha=.45;
    // Historical measurement endpoints, not occupied cells.
    for(const p of state.observations)dot(p.x,p.y,2,colors[p.side]||"#007e83");
    ctx.globalAlpha=1;
  }
  if(layers.trail&&state){
    for(let i=1;i<state.trail.length;i++){
      const a=state.trail[i-1],b=state.trail[i];
      if(b.t-a.t<=500&&!!a.calibrated===!!b.calibrated)line(a,b,a.trusted&&b.trusted?"#e17b20":"#929aa3",2.3,a.trusted&&b.trusted?[]:[3,4]);
      else {dot(a.x,a.y,2,"#e17b20");dot(b.x,b.y,2,"#e17b20");}
    }
    for(const wp of state.waypoints){if(wp.pose){
      dot(wp.pose.x,wp.pose.y,4,"#fff","#e17b20");
      const goal=arena.waypoints[wp.waypoint];if(goal)line(wp.pose,goal,"#9e4ca5",1.5,[3,3]);
    }}
  }
  if(layers.events&&state){
    for(const e of state.events||[]){
      if(!Number.isFinite(e.x_mm)||!Number.isFinite(e.y_mm))continue;
      const imu=e.kind.startsWith("imu_")||e.kind.startsWith("range_"),abort=e.kind==="route_abort";
      const col=imu?"#4963b6":abort?"#8e3d15":"#a22e50";
      dot(e.x_mm,e.y_mm,imu?5:4,col,"#fff");
    }
  }
  if(layers.rays&&state&&!state.stale&&!browserDown){
    for(const ray of state.rays){
      const [x0,y0,x1,y1]=ray.coords;
      line({x:x0,y:y0},{x:x1,y:y1},colors[ray.side],1.6,[4,3]);
      dot(x1,y1,4,colors[ray.side],"#fff");
    }
  }
  ctx.restore();
  if(layers.plan)for(const wp of arena.waypoints){
    if(arena.continuous_path&&(wp.id===0||wp.id===arena.legs.length))continue;
    const passed=wp.id<=last, next=wp.id===active+1&&active>=0;
    dot(wp.x,wp.y,next?6:4.5,passed?"#d9f1e4":next?"#2466dc":"white",passed?"#267c53":"#326cc4");
    ctx.font="bold "+(W<550?9:11)+"px Segoe UI";ctx.fillStyle=passed?"#24774f":"#234b85";
    ctx.fillText(wp.name||("W"+wp.id),X(wp.x),Y(wp.y)-9);
  }
  if(pose&&Number.isFinite(pose.x)&&Number.isFinite(pose.y)&&
      pose.x>=0&&pose.x<=arena.width_mm&&pose.y>=-apron&&pose.y<=arena.height_mm){
    const alpha=pose.heading_deg*Math.PI/180;
    const radius=Math.max(7,arena.robot_radius_mm*s);
    ctx.save();ctx.translate(X(pose.x),Y(pose.y));ctx.rotate(-alpha);
    const trusted=pose.trusted&&!state.stale&&!browserDown;
    ctx.fillStyle=trusted?"#007e83":"#7d8996";
    ctx.strokeStyle="#fff";ctx.lineWidth=2;
    ctx.beginPath();ctx.arc(0,0,radius,0,Math.PI*2);ctx.fill();ctx.stroke();
    ctx.beginPath();ctx.moveTo(radius+6,0);ctx.lineTo(-radius*.2,-radius*.62);ctx.lineTo(-radius*.2,radius*.62);ctx.closePath();ctx.fillStyle="#fff";ctx.fill();ctx.strokeStyle=trusted?"#005e64":"#596470";ctx.lineWidth=1;ctx.stroke();
    ctx.restore();
  }
  ctx.strokeStyle="#546c82";ctx.lineWidth=1.25;ctx.strokeRect(bounds.x,bounds.y,bounds.w,bounds.h);
  ctx.fillStyle="#5d7287";ctx.font=(W<550?9:10)+"px Segoe UI";ctx.textAlign="center";
  for(let x=0;x<=arena.width_mm;x+=200)ctx.fillText(String(x),X(x),bottom+14);
  ctx.textAlign="right";
  for(let y=0;y<=arena.height_mm;y+=200)ctx.fillText(String(y),ox-5,Y(y)+3);
  ctx.textAlign="left";ctx.fillText("X (mm) →",X(arena.width_mm)-49,bottom+28);
  ctx.fillText("Y ↑",ox-18,bounds.y-8);
}

function td(row,value,klass=""){const cell=document.createElement("td");cell.textContent=value;if(klass)cell.className=klass;row.append(cell);return cell;}
function drawTable(){
  if(!arena)return;
  const frag=document.createDocumentFragment(),d=state?.live;
  const records=new Map((state?.waypoints||[]).map(x=>[x.waypoint,x]));
  for(const leg of arena.legs){
    const i=leg.segment, a=arena.waypoints[i],b=arena.waypoints[i+1],wp=records.get(i+1);
    const row=document.createElement("tr");
    const active=d?.route_state===2&&(d.phase<7||d.phase===18)&&!state?.dynamic?.dyn_owns&&d.segment===i;
    const failed=(d?.route_state===4||d?.route_state===5)&&d.failed_segment===i+1;
    const passed=!!d&&d.last_wp>=i+1;
    row.className=failed?"failed":active?"active":passed?"passed":"";
    const owns=d?.segment===i;
    const target=wp?.target_mm??(owns?d.planned_mm:leg.target_mm);
    const head=wp?.target_heading_deg??(owns?d.planned_heading_deg:leg.heading_deg);
    const act=wp?.actual_mm??(arena.continuous_path?null:failed&&d.failure_kind===2?d.failure_mm:active&&d.motion_kind===2&&d.phase>=5?d.actual_mm:null);
    const turn=wp&&Math.abs(wp.commanded_turn_deg)>=(state?.config?.turn_min_deg??3)?wp.commanded_turn_deg-wp.actual_turn_deg:null;
    td(row,(a.name||("W"+i))+" → "+(b.name||("W"+(i+1))));td(row,num(arena.continuous_path?leg.target_mm:Math.hypot(b.x-a.x,b.y-a.y),1));
    td(row,num(target,1));td(row,num(act,1));td(row,Number.isFinite(act)?num(target-act,2):"—");
    td(row,num(wp?.error?.cross_mm,1));td(row,num(wp?.error?.endpoint_error_mm,1));
    td(row,num(head,2));td(row,num(turn,2));td(row,num(wp?wp.duration_ms/1000:null,2));
    const c=td(row,""),tag=document.createElement("span");tag.className="status-tag "+(failed?"bad":active?"active":passed?"good":"");
    tag.textContent=failed?"ABORT":active?"ĐANG CHẠY":passed?(wp?"PASS":"PASS · chờ log"):"CHỜ";
    c.append(tag);frag.append(row);
  }
  $("waypointRows").replaceChildren(frag);
}

const eventNames={range_pause:"Chờ ToF mới",range_resume:"Tiếp tục sau ToF",imu_pause:"IMU tạm dừng",imu_resume:"IMU tiếp tục",imu_failed:"Phục hồi thất bại",route_abort:"Dừng hành trình",suspected_contact:"Nghi tiếp xúc",map_overlap_estimate:"Thân giao map (ước lượng)",close_ray:"Tia ToF gần",drive_anomaly:"Bất thường truyền động"};
function renderEvents(){
  const frag=document.createDocumentFragment();
  for(const e of (state?.events||[]).slice(-30).reverse()){
    const r=document.createElement("tr");
    td(r,num(e.time_ms/1000,2));td(r,e.phase>=7&&e.phase<=9?"S → W0":e.phase>=10&&e.phase<=15?"Về đích":e.phase===16||e.phase===17?"Xoay lúc xuất phát":"Đoạn "+(e.segment+1));
    td(r,eventNames[e.kind]||e.kind);td(r,num(e.x_mm,1)+", "+num(e.y_mm,1)+(e.pose_trusted?"":" *"));
    td(r,e.obstacle||"—");td(r,num(e.clearance_mm,1));td(r,e.evidence);
    frag.append(r);
  }
  $("eventRows").replaceChildren(frag);
}
function render(){
  if(!state){drawMap();drawTable();return;}
  const d=state.live,c=state.config,pose=state.pose,ss=state.status||{};
  const stale=state.stale||browserDown;
  const isReplay=state.mode==="replay";
  const connection=$("connection");
  connection.className="connection "+(browserDown?"bad":isReplay?"replay":stale?(d?"bad":"waiting"):"good");
  connection.replaceChildren(document.createElement("i"),document.createTextNode(
    browserDown?"MẤT KẾT NỐI WEB":isReplay?(state.connection==="replay_finished"?"REPLAY · KẾT THÚC":"REPLAY CSV"):
    stale?(d?"BLE · DỮ LIỆU CŨ":"BLE · CHỜ GÓI"):"BLE · TRỰC TIẾP"));
  const mismatch=state.mismatch||[];
  const notice=$("notice");
  let message=browserDown?"Mất kết nối với máy chủ web. Dữ liệu trên màn hình không còn trực tiếp.":state.message;
  if(stale&&d&&!isReplay)message+=" · Gói live cuối "+num(state.age_s,1)+" s trước; không nội suy chuyển động.";
  if(!state.config_seen)message+=" · Chưa nhận CONFIG; đang dùng gốc bản đồ danh định.";
  if(mismatch.length)message+=" · KHÁC CẤU HÌNH: "+mismatch.join("; ");
  notice.textContent=message;notice.className="notice "+((stale||isReplay||mismatch.length)?"warn":"");
  badge("mapBadge",mismatch.length?"CẦN ĐỐI CHIẾU":state.dynamic?.hit_count?"MAP + LỚP VẬT MỚI":"BẢN ĐỒ TĨNH",mismatch.length?"warn":"");
  if(arena)put("mapSubtitle",arena.width_mm+" × "+arena.height_mm+" mm · "+arena.grid_w+" × "+arena.grid_h+" ô · "+arena.fixed.length+" vật cản");
  const minY=arena?.entry?Math.min(-110,(arena.finish?.y??0)-25):0;
  const outside=pose&&arena&&(pose.x<0||pose.x>arena.width_mm||pose.y<minY||pose.y>arena.height_mm);
  put("mapNote","Gốc odometry quy chiếu tại lúc khởi động; đường xanh là tuyến danh định, đường cam là pose ước lượng. "+
     "Điểm đo rời, không xác nhận ô có vật cản. "+(outside?"Vị trí ước lượng hiện nằm ngoài sân! ":"")+
     (stale?"Dữ liệu cũ; đã ẩn tia hiện tại.":""));
  put("sensorNote",state.mounts_calibrated?"Vị trí lắp đo thực từ sensor_mounts.json. Tia từ pose ước lượng.":"Góc tia lấy từ sensor_mounts.json; vị trí lắp chưa hiệu chuẩn.");
  if(d){
    const max=d.max_segments||arena?.legs.length||8;
    put("progress",d.route_state===8?"ĐÃ VỀ ĐÍCH":d.last_wp+" / "+max);$("progressFill").style.width=(d.route_state===8?100:clamp(100*d.last_wp/max,0,100))+"%";
    const from=arena?.waypoints[d.segment],to=arena?.waypoints[d.segment+1];
    const legText=(from?.name||("W"+d.segment))+" → "+(to?.name||("W"+(d.segment+1)));
    put("segmentText",d.route_state===8?"Đã qua đích (ước lượng pose)":d.route_state===7?"Đang qua vạch đích":
      d.route_state===2&&(d.phase===16||d.phase===17)?"Xoay lúc xuất phát":
      d.route_state===2&&d.phase>=7&&d.phase<=9?"Tiến vào sân S → W0":
      d.route_state===2?legText:d.route_state===3?"Đã đến điểm chờ đích":
      d.route_state===6?"Đã đạt giới hạn đoạn":d.route_state===4?"Dừng tại đoạn "+d.failed_segment:"Chưa bắt đầu tuyến");
    put("elapsed",num(d.run_elapsed_ms/1000,1)+" s");put("uptime","MCU: "+num(d.time_ms/1000,1)+" s");
    put("position",pose?num(pose.x,1)+", "+num(pose.y,1):"—");
    put("heading",pose?"mm · góc "+num(pose.heading_deg,1)+"°"+(!pose.trusted?" · không tin cậy":""):"Chưa có pose");
    put("routeState",ss.route||"—");put("motionState","FSM: "+(ss.motion||"—")+" / "+(ss.phase||"—"));
    badge("navState",ss.nav||"—",ss.nav==="GO"?"good":ss.nav==="HOLD"?"bad":"warn");
    badge("sensorState",ss.sensor||"—",ss.sensor==="READY"?"good":ss.sensor==="FAILED"?"bad":"warn");
    for(const side of sides){
      const row=document.querySelector('[data-side="'+side+'"]'), valid=!!d[side+"_valid"]&&!!d[side+"_online"]&&!stale;
      let val=row.querySelector(".sensor-value"),meta=row.querySelector(".sensor-meta");
      val.textContent=valid?d[side+"_mm"]+" mm":"—";
      val.className="sensor-value "+(!valid?"invalid":side==="front"&&d.front_range===2?"danger":"");
      meta.textContent=(stale?"Dữ liệu cũ":!d[side+"_online"]?"OFFLINE":!d[side+"_valid"]?"INVALID":"VALID")+" · tuổi "+age(d[side+"_age_ms"])+" · raw "+d[side+"_raw_status"];
    }
    put("rpmL",num(d.left_rpm,2));put("rpmR",num(d.right_rpm,2));put("targetL",num(d.left_target_rpm,2));put("targetR",num(d.right_target_rpm,2));put("pwmL",num(d.left_pwm));put("pwmR",num(d.right_pwm));put("tickL",num(d.left_ticks));put("tickR",num(d.right_ticks));
    put("motionProgress",d.motion_kind===1?"Quay: "+num(d.actual_deg,2)+" / "+num(d.target_deg,2)+"°":d.motion_kind===2?"Tiến: "+num(d.actual_mm,1)+" / "+num(d.target_mm,1)+" mm":"Chuyển động: IDLE");
    put("gyro",(d.gyro_trusted?"TRUSTED":"UNTRUSTED")+" / "+age(d.gyro_age_ms));
    put("i2c",d.i2c_failures+" · 0x"+d.i2c_error.toString(16).toUpperCase());put("holdResume",d.hold_count+" / "+d.resume_count);
    const rs=d.mission_recovery_state;
    const rt=["Bình thường","Đang phục hồi, PWM=0","Chờ ToF hợp lệ / kiểm tra hành lang","Đã tiếp tục","Dừng an toàn","Phục hồi → A*"];
    put("recoveryStatus",rs===255||rs===undefined?"Firmware cũ — không có dữ liệu R16.6.1":
      (rt[rs]||"—")+" · số lần "+d.mission_pauses+" / tiếp tục "+d.mission_resumes+
      " · thời gian "+num(d.mission_pause_total_ms/1000,2)+" s · trôi bánh "+num(d.mission_drift_mm,1)+" mm, "+num(d.mission_drift_deg,2)+"°");
    const ic=["—","NACK","TIMEOUT","SDA thấp","SCL thấp","WRONG START","Khác","MPU config"];
    put("fastStatus","I2C: "+(ic[d.i2c_fault_class]||"—")+" · nhanh "+(d.fast_successes??0)+"/"+(d.fast_attempts??0)+" · chuyển full "+(d.fast_fallbacks??0));
    put("poseCorrection",d.pose_corrected_mask?"Đoạn hiệu chỉnh: 0x"+d.pose_corrected_mask.toString(16)+" · ΔL "+num(d.pose_delta_mm,2)+" mm · Δgóc "+num(d.pose_delta_deg,2)+"°":"Chưa có hiệu chỉnh waypoint");
    put("filterStatus",rs===255||rs===undefined?"—":"Kalman: hệ số gyro "+num(d.kalman_gain,3)+" · phương sai bước "+num(d.kalman_variance,6)+" rad²");
    const tr=state.tracking;
    put("trackingStatus",tr?"Lệch ngang "+num(tr.cross_mm,1)+" mm · hở map "+num(tr.clearance_mm,1)+" mm · gần "+tr.obstacle+" (ước lượng)":"—");
    put("quality",ss.quality||"—");put("detail",ss.detail||"—");$("detail").className="detail "+(d.route_state===4||d.motion_state===5?"bad":"");
    badge("runLabel",d.run_start_ms?"RUN "+d.run_start_ms+" ms":"CHƯA BẮT ĐẦU");
  }else{
    put("progress","— / "+(arena?.legs.length??8));$("progressFill").style.width="0";
  }
  const dy=state.dynamic;
  put("dynamicState",dy?(dy.dyn_execute?(dy.anchor_active?(arena?.continuous_path?"A* · MỐC SW1":"TỰ HÀNH · W2 OK"):"CHỜ MỐC TỌA ĐỘ"):"A* TẮT")+" · "+dy.state_name+" / "+dy.reason_name+
    " · Lần lập "+dy.plan_serial+" · Điểm "+dy.path_index+"/"+dy.path_count+" · Vật "+dy.hit_count:"Chưa nhận gói A*");
  put("navTrace",dy?"Vùng: "+(["CLEAR","CAUTION","REPLAN","HOLD"][dy.zone]??"—")+" · pose map ("+num(dy.map_x,0)+", "+num(dy.map_y,0)+") · scale "+num(dy.distance_scale,3)+" · nav max "+num(dy.max_update_ms)+" ms"+(dy.pivot_active?" · PIVOT có kiểm tra":"")+" · bước "+num(dy.local_step_serial)+
    " · "+(["QUAN SÁT","ĐƯỜNG THÔNG","VẬT BÊN NGOÀI TUYẾN","GIẢM TỐC","LẬP LẠI A*","DỪNG BẢO VỆ","RA ĐÍCH","HOÀN THÀNH"][dy.flow]??"—")+
    " · nối tiến "+num(dy.rolling_extensions)+" · cửa đích X="+num(dy.goal_x)+" · đổi cửa "+num(dy.exit_replans):"—");
  put("dynamicLeg",dy&&dy.last_leg_index?"Chặng "+dy.last_leg_serial+"."+dy.last_leg_index+
    " · "+num(dy.last_actual_mm,1)+"/"+num(dy.last_target_mm,1)+" mm · Sai số pose "+num(dy.last_pose_error,1)+" mm":"Chưa có chặng mới hoàn thành");
  if(dy?.dyn_owns&&d&&d.route_state===2&&(d.phase<7||d.phase===18)){
    put("segmentText","Tuyến động · từ quãng cố định "+(d.segment+1));
    put("progress",dy.path_index+" / "+dy.path_count);
    $("progressFill").style.width=clamp(dy.path_count?100*dy.path_index/dy.path_count:0,0,100)+"%";
  }
  badge("cruise",num(c.cruise_rpm??arena?.cruise_rpm,1)+" RPM");
  put("linkStats","RBT5 · "+state.received+" live · "+state.missing+" seq thiếu · "+state.skipped+" mẫu bỏ · "+state.observations.length+" điểm đo");
  drawMap();drawTable();renderEvents();
}

function connect(){
  clearTimeout(reconnectTimer);
  const url=(location.protocol==="https:"?"wss:":"ws:")+"//"+location.host+"/ws";
  socket=new WebSocket(url);
  socket.onmessage=e=>{
    try{state=JSON.parse(e.data);lastWsAt=performance.now();browserDown=false;render();}catch(err){console.error(err);}
  };
  socket.onclose=()=>{
    browserDown=true;
    if(state)render();else {put("notice","Mất kết nối máy chủ, đang thử lại...");}
    reconnectTimer=setTimeout(connect,1800);
  };
  socket.onerror=()=>socket.close();
}
document.querySelectorAll("[data-layer]").forEach(e=>e.addEventListener("change",()=>{layers[e.dataset.layer]=e.checked;drawMap();}));
new ResizeObserver(drawMap).observe(canvas);
setInterval(()=>{
  if(state&&!browserDown&&performance.now()-lastWsAt>2500){
    browserDown=true;render();
  }
},500);
fetch("/api/map",{cache:"no-store"}).then(r=>{
  if(!r.ok)throw new Error("map load failed");return r.json();
}).then(m=>{arena=m;render();connect();}).catch(e=>{put("notice","Không tải được bản đồ. "+e.message);});
