#include "r164_terminal.h"
#include "v53c1_route_executor.h"
#include "navigation_safety.h"
#include <math.h>
#include "robot_math.h"
#define RAD 0.01745329252f
#define EXIT_WAIT_MS 10000U
static uint32_t phase_since,stable_since;
static uint8_t correction_count,stage_retry,blocked_count;
static uint32_t blocked_stamp;
#define wrap RobotMath_Wrap180
static uint8_t fresh(const R162Input *i,uint8_t k){
 return i->valid[k]&&i->stamp[k]&&i->now-i->stamp[k]<=ROBOT_R162_FRESH_MS&&
 i->mm[k]>ROBOT_V51_FRONT_HARD_STOP_MM;
}
static uint8_t pose_good(const R162Input *i){
 return i->gyro_ok&&i->gyro_age<=ROBOT_MOTION_MAX_GYRO_AGE_MS&&isfinite(i->x)&&isfinite(i->y)&&
 isfinite(i->gyro_rad)&&fabsf(wrap(i->heading_deg-i->gyro_world_deg))<=8.0f&&
 fabsf(i->gyro_consistency_deg)<=ROBOT_POSE_GYRO_CONSISTENCY_MAX_DEG;
}
uint8_t R164_LinePermitted(const R162Input *raw,const MotionRuntime *m){
 /* No blanket IR disable. A line event is allowed only during the
  * designated straight crossing, in its measured pose window. No turning
  * on the line, no permission in normal/dynamic maze paths. */
 if(raw->sw2||!pose_good(raw))return 0;
 uint8_t p=v53c1_snapshot.phase,state=v53c1_snapshot.state;
#if !ROBOT_CONTINUOUS_COURSE
 if(ROBOT_R164_ENTRY_ENABLE&&
    (state==V53C1_READY||(state==V53C1_RUNNING&&
     (p==C1_ENTRY_DISPATCH||p==C1_ENTRY_WAIT||p==C1_ENTRY_SETTLE)))){
  float scale=R163_PROFILE_VERIFIED?R163_PHYSICAL_PER_ENCODER:1.0f;
  float x=ROBOT_V53D1_START_X_MM+(raw->x-ROBOT_V53D1_START_X_MM)*scale;
  float y=ROBOT_V53D1_START_Y_MM+(raw->y-ROBOT_V53D1_START_Y_MM)*scale;
  if(!fresh(raw,1))return 0;
  if(state==V53C1_READY&&(fabsf(x-300)>5||fabsf(y+50)>5))return 0;
  if(p==C1_ENTRY_WAIT&&(m->kind!=MOTION_FORWARD||m->target_mm>ROBOT_R164_ENTRY_ENCODER_MM+1))return 0;
  return fabsf(x-ROBOT_R164_ENTRY_X_MM)<=ROBOT_R164_GATE_X_TOL_MM&&
    fabsf(y)<=ROBOT_R164_LINE_WINDOW_MM&&
    fabsf(wrap(raw->gyro_world_deg-90.0f))<=ROBOT_R164_GATE_HEADING_TOL_DEG;
 }
#endif
 if(state==V53C1_EXITING&&(p==C1_EXIT_FORWARD_DISPATCH||p==C1_EXIT_FORWARD_WAIT||p==C1_EXIT_SETTLE)){
  R162Input i;
  if((!ROBOT_CONTINUOUS_COURSE&&!fresh(raw,1))||
     !R162_TransformAnchored(raw,&i)||!pose_good(&i))return 0;
  if(p==C1_EXIT_FORWARD_WAIT&&m->kind!=MOTION_FORWARD)return 0;
  return fabsf(i.x-R165_ExitTargetX())<=ROBOT_R164_GATE_X_TOL_MM&&i.x>1265.0f&&i.x<1735.0f&&
    i.y>=ROBOT_R164_EXIT_IR_MIN_Y_MM&&i.y<=ROBOT_R164_LINE_WINDOW_MM&&
    fabsf(wrap(i.gyro_world_deg+90.0f))<=ROBOT_R164_GATE_HEADING_TOL_DEG;
 }
 return 0;
}
static void phase(uint8_t p,uint32_t now){v53c1_snapshot.phase=p;phase_since=now;stable_since=0;blocked_count=0;blocked_stamp=0;}
static uint8_t fail(const R162Input *i,MotionRuntime *m,uint8_t reason){
 if(m->state!=MOTION_ABORT)MotionRuntime_SensorFault(m,MOTION_REPLAN_FAILED,i->now,i->gyro_rad,i->left,i->right);
 m->speed_cap_rpm=0;r162_snapshot.flow=5;v53c1_snapshot.state=V53C1_ABORT;v53c1_snapshot.reason=reason;
 v53c1_snapshot.failure_motion_kind=m->kind;v53c1_snapshot.failure_motion_reason=m->reason;
 v53c1_snapshot.failure_travel_mm=m->travel_mm;v53c1_snapshot.failure_turn_deg=m->actual_deg;
 v53c1_snapshot.run_stop_ms=i->now;v53c1_snapshot.run_elapsed_ms=i->now-v53c1_snapshot.run_start_ms;
 /* preserve exit phase in telemetry; do not fabricate a failed W8. */
 return 1;
}
static uint8_t clear_for_move(const R162Input *i){
#if ROBOT_CONTINUOUS_COURSE
 return i->nav!=NAV_HOLD&&!i->ir;
#else
 if(i->nav!=NAV_GO||i->ir)return 0;
 return R165_SidesClear(i)&&
    (!i->valid[1]||i->now-i->stamp[1]>ROBOT_R162_FRESH_MS||
      i->mm[1]>ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM);
#endif
}
static uint8_t clearance_stable(const R162Input *i){
 if(!clear_for_move(i)){stable_since=0;return 0;}
 if(!stable_since)stable_since=i->now;
 return i->now-stable_since>=300U;
}
#if !ROBOT_CONTINUOUS_COURSE
static uint8_t confirmed_block(const R162Input *i,float need){
 // Distinct fresh samples only. Missing/invalid data is never free or
 // proof that another lane is clear.
 if(!i->valid[1]||!i->stamp[1]||i->now-i->stamp[1]>ROBOT_R162_FRESH_MS){blocked_count=0;return 0;}
 if(i->stamp[1]!=blocked_stamp){
  if(blocked_stamp&&i->stamp[1]-blocked_stamp>ROBOT_R162_CONFIRM_GAP_MS)blocked_count=0;
  blocked_stamp=i->stamp[1];
  if(i->mm[1]<need){if(blocked_count<ROBOT_R162_CONFIRM_SAMPLES)blocked_count++;}
  else blocked_count=0;
 }
 return blocked_count>=ROBOT_R162_CONFIRM_SAMPLES;
}
#endif
static uint8_t alternate_or_fail(const R162Input *raw,const R162Input *world,MotionRuntime *m){
 if(R165_AlternateExit(raw,m))return 1;
 return fail(world,m,V53C1_EXIT_BLOCKED);
}
void R164_RecoveryAdvanceClocks(uint32_t elapsed){
 if(phase_since)phase_since+=elapsed;
 stable_since=0;blocked_count=0;blocked_stamp=0;
}
uint8_t R164_ExitUpdate(const R162Input *raw,MotionRuntime *m,uint8_t(*turn)(float),uint8_t(*forward)(float,float)){
 uint8_t state=v53c1_snapshot.state;
 if(state!=V53C1_STAGING_REACHED&&state!=V53C1_EXITING)return 0;
 R162Input i;
 if(!R162_TransformAnchored(raw,&i)){
  if(state==V53C1_STAGING_REACHED){v53c1_snapshot.reason=V53C1_EXIT_CAL_REQUIRED;return 1;}
  return fail(raw,m,V53C1_EXIT_CAL_REQUIRED);
 }
 /* raw->ir is the effective IR (line permission already evaluated by app).
  * No motion is allowed on stale pose or outside the crossing corridor. */
 if(i.sw2||i.ir||!pose_good(&i)||m->state==MOTION_ABORT||!m->armed)return fail(&i,m,V53C1_EXIT_UNSAFE);
 r162_snapshot.raw_x=raw->x;r162_snapshot.raw_y=raw->y;
 r162_snapshot.map_x=i.x;r162_snapshot.map_y=i.y;r162_snapshot.map_heading=i.gyro_world_deg;
 if(state==V53C1_STAGING_REACHED){
  if(!R162_ExitStagingPose(i.x,i.y)){
   if(!stage_retry&&R162_ReturnToStaging(raw,m)){stage_retry=1;return 1;}
   return fail(&i,m,V53C1_EXIT_POSE);
  }
  if(!R162_ExitClear(i.x,i.y))return alternate_or_fail(raw,&i,m);
  v53c1_snapshot.state=V53C1_EXITING;v53c1_snapshot.reason=V53C1_OK;v53c1_snapshot.run_stop_ms=0;
  correction_count=0;r162_snapshot.flow=6;m->speed_cap_rpm=ROBOT_R164_GATE_RPM;phase(C1_EXIT_TURN_DISPATCH,i.now);return 1;
 }
 v53c1_snapshot.run_elapsed_ms=i.now-v53c1_snapshot.run_start_ms;
 uint8_t p=v53c1_snapshot.phase;
 if(fabsf(i.x-R165_ExitTargetX())>ROBOT_R164_GATE_X_TOL_MM||i.x<=1265.0f||i.x>=1735.0f||
    i.y>100||i.y<ROBOT_R164_EXIT_MIN_Y_MM||
    (p!=C1_EXIT_FORWARD_WAIT&&p!=C1_EXIT_SETTLE&&i.y<=65.0f))return fail(&i,m,V53C1_EXIT_POSE);
 if((p==C1_EXIT_FORWARD_WAIT||p==C1_EXIT_SETTLE)&&fabsf(wrap(i.gyro_world_deg+90))>ROBOT_R164_GATE_HEADING_TOL_DEG)return fail(&i,m,V53C1_EXIT_POSE);
 if(p==C1_EXIT_TURN_WAIT||p==C1_EXIT_FORWARD_WAIT){
  // Completion is independent of an obstacle beyond the exit: stop
  // once the rear has already cleared the line, not by contacting it.
  if(p==C1_EXIT_FORWARD_WAIT&&i.y<=ROBOT_R165_FINISH_Y_MM&&
     (m->state==MOTION_RUNNING||m->state==MOTION_HOLD)){
   if(!MotionRuntime_FinishAtGoal(m,i.now,i.gyro_rad,i.left,i.right))return fail(&i,m,V53C1_EXIT_UNSAFE);
  }
#if !ROBOT_CONTINUOUS_COURSE
  if((m->state==MOTION_RUNNING||m->state==MOTION_HOLD)&&!R165_SidesClear(&i))
   return fail(&i,m,V53C1_EXIT_UNSAFE);
  if(p==C1_EXIT_FORWARD_WAIT&&m->state==MOTION_HOLD&&i.y>65.0f&&
     confirmed_block(&i,ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM))
   return alternate_or_fail(raw,&i,m);
#endif
  if(m->state==MOTION_DONE){
   if(m->reason!=MOTION_REACHED)return fail(&i,m,V53C1_EXIT_UNSAFE);
   phase(p==C1_EXIT_TURN_WAIT?C1_EXIT_TURN_SETTLE:C1_EXIT_SETTLE,i.now);
  }else if(m->state!=MOTION_RUNNING&&m->state!=MOTION_HOLD)return fail(&i,m,V53C1_EXIT_UNSAFE);
  return 1;
 }
 if(p==C1_EXIT_TURN_SETTLE||p==C1_EXIT_SETTLE){
  if(i.now-phase_since>2000)return fail(&i,m,V53C1_EXIT_UNSAFE);
  if(m->settled_samples<ROBOT_MOTION_SETTLE_SAMPLES)return 1;
  if(p==C1_EXIT_TURN_SETTLE){phase(C1_EXIT_TURN_DISPATCH,i.now);return 1;}
  if(i.y>ROBOT_R165_FINISH_Y_MM||i.y<ROBOT_R164_EXIT_MIN_Y_MM)return fail(&i,m,V53C1_EXIT_POSE);
  m->speed_cap_rpm=0;r162_snapshot.flow=7;v53c1_snapshot.state=V53C1_FINISH_REACHED;v53c1_snapshot.reason=V53C1_OK;
  v53c1_snapshot.run_stop_ms=i.now;v53c1_snapshot.phase=0;return 1;
 }
 if(i.now-phase_since>EXIT_WAIT_MS)return fail(&i,m,V53C1_EXIT_UNSAFE);
 if(p==C1_EXIT_TURN_DISPATCH){
  if(!R162_ExitClear(i.x,i.y))return alternate_or_fail(raw,&i,m);
#if !ROBOT_CONTINUOUS_COURSE
  if(i.nav==NAV_HOLD&&confirmed_block(&i,ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM))
   return alternate_or_fail(raw,&i,m);
#endif
  if(!clearance_stable(&i))return 1;
  float e=wrap(-90.0f-i.gyro_world_deg);
  if(fabsf(e)<ROBOT_MOTION_TURN_MIN_DEG){phase(C1_EXIT_FORWARD_DISPATCH,i.now);return 1;}
  if(correction_count>=3)return fail(&i,m,V53C1_EXIT_POSE);
  if(turn(e)){correction_count++;phase(C1_EXIT_TURN_WAIT,i.now);}return 1;
 }
 if(p==C1_EXIT_FORWARD_DISPATCH){
  if(fabsf(wrap(i.gyro_world_deg+90))>ROBOT_R164_GATE_HEADING_TOL_DEG)return fail(&i,m,V53C1_EXIT_POSE);
  if(!R162_ExitClear(i.x,i.y))return alternate_or_fail(raw,&i,m);
  float distance=i.y-ROBOT_R164_EXIT_Y_MM;
#if !ROBOT_CONTINUOUS_COURSE
  const float need=i.y-ROBOT_R164_EXIT_CHECK_Y_MM+ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM;
  if(confirmed_block(&i,need))
   return alternate_or_fail(raw,&i,m);
#endif
  if(!clearance_stable(&i))return 1;
#if !ROBOT_CONTINUOUS_COURSE
  /* Use measured obstructions in addition to the surveyed gate. */
  if(fresh(&i,1)&&i.mm[1]<need)return 1;
#endif
  if(forward(distance/r162_snapshot.scale,i.gyro_rad+wrap(-90-i.gyro_world_deg)*RAD))phase(C1_EXIT_FORWARD_WAIT,i.now);
  return 1;
 }
 return fail(&i,m,V53C1_EXIT_UNSAFE);
}
