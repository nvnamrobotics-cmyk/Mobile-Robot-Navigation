#include "v53c1_route_executor.h"
#include "v53c_fixed_course.h"
#include "competition_arena.h"
#include "navigation_safety.h"
#include "robot_config.h"
#include <math.h>
#include "robot_math.h"
#include <stdlib.h>
#include <string.h>
#define C1_PI 3.14159265358979323846f
#define C1_RAD_TO_DEG (180.0f/C1_PI)
#define C1_CELL_MM 50.0f
#define C1_HEIGHT_MM 1200.0f
#define C1_PHASE_TURN_DISPATCH 1U
#define C1_PHASE_TURN_WAIT 2U
#define C1_PHASE_TURN_PAUSE 3U
#define C1_PHASE_FORWARD_DISPATCH 4U
#define C1_PHASE_FORWARD_WAIT 5U
#define C1_PHASE_FORWARD_PAUSE 6U
V53C1Snapshot v53c1_snapshot;
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U
static uint32_t step_ms,phase_ms,first_dispatch_reject_ms;
static uint8_t dispatch_reject_active;
static uint32_t front_wait_since_ms,front_clear_since_ms;
static uint8_t front_wait_active;
static float initial_gyro_rad;
#endif
static float wrap_deg(float a){
  while(a>180.0f)a-=360.0f;
  while(a<=-180.0f)a+=360.0f;
  return a;
}
static uint8_t c1_valid_route(void){
  if(v53c_fixed_snapshot.profile_id!=V53C_FIXED_PROFILE_ID ||
     v53c_fixed_snapshot.arena_status!=ARENA_OK ||
     v53c_fixed_snapshot.route_status!=V53_ROUTE_READY ||
     v53c_fixed_snapshot.validate_status!=V53_ROUTE_READY ||
     !Arena_IsReady() ||
     RoutePlan_Validate(&v53c_fixed_route)!=V53_ROUTE_READY)return 0U;
  return 1U;
}
void V53C1_PreviewBuild(void){
  memset(&v53c1_snapshot,0,sizeof(v53c1_snapshot));
  v53c1_snapshot.profile_id=V53C1_PROFILE_ID;
  v53c1_snapshot.initial_heading_deg=V53C1_START_HEADING_DEG;
  v53c1_snapshot.build_attempted=1U;
  if(!c1_valid_route()){
    v53c1_snapshot.reason=V53C1_BAD_ROUTE;return;
  }
  const uint16_t n=v53c_fixed_route.waypoint_count;
  if(n<2U||n>V53C1_MAX_SEGMENTS+1U){
    v53c1_snapshot.reason=V53C1_TOO_MANY_SEGMENTS;return;
  }
  const ArenaCell a0=v53c_fixed_route.waypoints[0];
  const ArenaCell goal=v53c_fixed_route.waypoints[n-1U];
  if(a0.x!=V53C_START_CELL_X || a0.y!=V53C_START_CELL_Y ||
     goal.x!=V53C_STAGE_CELL_X || goal.y!=V53C_STAGE_CELL_Y){
    v53c1_snapshot.reason=V53C1_BAD_ROUTE;return;
  }
  /* R16.6 diagnostic: zero distance trims as in the last user log. */
  static const float distance_trim_mm[V53C1_MAX_SEGMENTS] = {
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
  };

  float previous = V53C1_START_HEADING_DEG;
#if ROBOT_R164_ENTRY_ENABLE
  ArenaCell w1=v53c_fixed_route.waypoints[1];
  if(!Arena_WorldSegmentClear(ROBOT_R164_ENTRY_X_MM,ROBOT_R164_ENTRY_Y_MM,
      (w1.x+.5f)*C1_CELL_MM,(23.5f-w1.y)*C1_CELL_MM)){
    v53c1_snapshot.reason=V53C1_BAD_ROUTE;return;
  }
#endif

  for (uint16_t i = 1U; i < n; i++) {
      ArenaCell a = v53c_fixed_route.waypoints[i - 1U];
      ArenaCell b = v53c_fixed_route.waypoints[i];

      /* Grid Y points DOWN, but physical +Y and +heading point UP/CCW. */
      float dx = ((float)b.x - (float)a.x) * C1_CELL_MM;
      float dy = ((float)a.y - (float)b.y) * C1_CELL_MM;
#if ROBOT_R164_ENTRY_ENABLE
      if(i==1U){dx=(b.x+.5f)*C1_CELL_MM-ROBOT_R164_ENTRY_X_MM;
          dy=(23.5f-b.y)*C1_CELL_MM-ROBOT_R164_ENTRY_Y_MM;}
#endif

      const float distance = sqrtf(dx * dx + dy * dy)
                           + distance_trim_mm[i - 1U];

      if (!isfinite(distance) || distance < 1.0f ||
          distance > ROBOT_MOTION_FORWARD_MAX_MM) {
          v53c1_snapshot.reason = V53C1_BAD_ROUTE;
          return;
      }
      static const float heading_trim_deg[V53C1_MAX_SEGMENTS] = {
          0.0f,  // Tai W0, huong W1
          0.0f,  // Tai W1, huong W2
          -2.0f,  // Tai W2, huong W3
          0.0f,  // Tai W3, huong W4
          -3.0f,  // Tai W4, huong W5
          -3.0f,  // Tai W5, huong W6
          0.0f,   // W6 -> W7: remove old trim; use measured pose corridor check
          0.0f    // R16.7: exact heading to W8 from revised W7
      };
      const float heading = wrap_deg(atan2f(dy, dx) * C1_RAD_TO_DEG
                                     + heading_trim_deg[i - 1U]);
    const float signed_turn=wrap_deg(heading-previous);
    if(!isfinite(heading)||!isfinite(signed_turn) ||
       fabsf(signed_turn)>ROBOT_MOTION_TURN_MAX_DEG){
      v53c1_snapshot.reason=V53C1_BAD_ROUTE;return;
    }
    const uint16_t j=i-1U;
    v53c1_snapshot.target_heading_deg[j]=heading;
    v53c1_snapshot.target_turn_deg[j]=signed_turn;
    v53c1_snapshot.target_distance_mm[j]=distance;
    v53c1_snapshot.segment_status[j]=V53C1_SEG_PREVIEW;
    if(fabsf(signed_turn)>=ROBOT_MOTION_TURN_MIN_DEG){
      v53c1_snapshot.turn_count++;
      v53c1_snapshot.command_count++;
    }
    v53c1_snapshot.command_count++; /* one forward per valid segment */
    previous=heading;
  }
  v53c1_snapshot.segment_count=(uint8_t)(n-1U);
  v53c1_snapshot.map_revision=Arena_GetRevision();
  v53c1_snapshot.route_valid=1U;
  v53c1_snapshot.state=V53C1_READY;
}
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U
static void abort_route(uint8_t reason,uint32_t now,
 MotionRuntime *motion,void (*emergency_stop)(void)){
  (void)now;
  if(v53c1_snapshot.state!=V53C1_RUNNING)return;
  const uint8_t i=v53c1_snapshot.current_segment;
  if(i<v53c1_snapshot.segment_count){
    v53c1_snapshot.segment_status[i]=V53C1_SEG_ABORT;
    v53c1_snapshot.segment_reason[i]=reason;
  }
  /* Preserve the true runtime failure BEFORE emergency_stop() overwrites it. */
  v53c1_snapshot.failed_segment_one_based=(uint8_t)(i+1U);
  if(motion){
    v53c1_snapshot.failure_motion_kind=motion->kind;
    v53c1_snapshot.failure_motion_reason=motion->reason;
    v53c1_snapshot.failure_travel_mm=motion->travel_mm;
    v53c1_snapshot.failure_turn_deg=motion->actual_deg;
  }
  v53c1_snapshot.run_stop_ms=now;
  v53c1_snapshot.run_elapsed_ms=(uint32_t)(now-v53c1_snapshot.run_start_ms);
  v53c1_snapshot.reason=reason;
  v53c1_snapshot.state=(reason==V53C1_ROUTE_CHANGED)?V53C1_STALE:V53C1_ABORT;
  v53c1_snapshot.stop_count++;
  dispatch_reject_active=0U;
  /* Stop the runtime as well; otherwise its next PI tick could reassert PWM. */
  if(motion && emergency_stop)emergency_stop();
}
/* Never abort the whole route on the FIRST temporary request rejection.
 * A stalled I2C sample can make the gyro stale between SW1 and dispatch.
 * Retry only while MotionRuntime is ARMED + READY/DONE (PWM is OFF), for
 * a bounded time. SW2/IR/gyro-offline/map changes still abort above.
 * Persistent rejection retains the original V53C1_REQUEST_REJECTED code. */
static void retry_or_abort(uint32_t now,MotionRuntime *motion,
                           void (*emergency_stop)(void)){
  if(motion->state==MOTION_ABORT && motion->reason==MOTION_SW2){
    abort_route(V53C1_SW2,now,motion,emergency_stop);return;
  }
  if(motion->state==MOTION_RECOVERY)return; /* dispatch detected transient I2C loss */
  if(motion->armed==0U ||
     (motion->state!=MOTION_READY && motion->state!=MOTION_DONE)){
    abort_route(V53C1_REQUEST_REJECTED,now,motion,emergency_stop);return;
  }
  if(!dispatch_reject_active){
    dispatch_reject_active=1U;first_dispatch_reject_ms=now;
  }
  if(v53c1_snapshot.dispatch_retry_count!=UINT16_MAX)
    v53c1_snapshot.dispatch_retry_count++;
  if((uint32_t)(now-first_dispatch_reject_ms)>=ROBOT_V53C1_DISPATCH_RETRY_MS)
    abort_route(V53C1_REQUEST_REJECTED,now,motion,emergency_stop);
}
static void dispatch_cleared(void){
  dispatch_reject_active=0U;
  front_wait_active=0U;
}
static uint8_t front_allows_dispatch(uint32_t now,uint8_t front_valid,
                                    uint8_t nav_decision,MotionRuntime *motion,
                                    void (*emergency_stop)(void)){
  if(!front_wait_active){
    if(front_valid && nav_decision!=NAV_HOLD)return 1U;
    front_wait_active=1U;
    front_wait_since_ms=now;
    front_clear_since_ms=0U;
    dispatch_reject_active=0U;
  }
  if((uint32_t)(now-front_wait_since_ms)>=ROBOT_V51_HOLD_TIMEOUT_MS){
    abort_route(V53C1_FRONT_WAIT_TIMEOUT,now,motion,emergency_stop);
    return 0U;
  }
  if(!front_valid || nav_decision!=NAV_GO){
    front_clear_since_ms=0U;
    return 0U;
  }
  if(front_clear_since_ms==0U)front_clear_since_ms=now;
  return (uint32_t)(now-front_clear_since_ms)>=ROBOT_V51_CLEAR_CONFIRM_MS;
}
static uint8_t wheels_settled(uint32_t now,MotionRuntime *motion,
                             void (*emergency_stop)(void)){
  if(motion->settled_samples>=ROBOT_MOTION_SETTLE_SAMPLES)return 1U;
  if((uint32_t)(now-phase_ms)>=ROBOT_MOTION_SETTLE_TIMEOUT_MS){
    motion->reason=MOTION_SETTLE_TIMEOUT;
    abort_route(V53C1_NOT_SETTLED,now,motion,emergency_stop);
  }
  return 0U;
}
static float heading_error_deg(uint8_t segment,float gyro_rad){
  const float current=V53C1_START_HEADING_DEG+
      (gyro_rad-initial_gyro_rad)*C1_RAD_TO_DEG;
  return wrap_deg(v53c1_snapshot.target_heading_deg[segment]-current);
}
#endif
uint8_t V53C1_Start(uint32_t now,float gyro_heading_rad){
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U && ROBOT_MOTION_OUTPUT_ENABLE == 1U && ROBOT_V53C1_START_ALIGNMENT_CONFIRMED == 1U
  if(v53c1_snapshot.state!=V53C1_READY || !v53c1_snapshot.route_valid ||
     !isfinite(gyro_heading_rad) ||
     Arena_GetRevision()!=v53c1_snapshot.map_revision ||
     !c1_valid_route())return 0U;
  v53c1_snapshot.state=V53C1_RUNNING;
  first_dispatch_reject_ms=0U;dispatch_cleared();
  v53c1_snapshot.phase=ROBOT_R164_ENTRY_ENABLE?C1_ENTRY_DISPATCH:C1_PHASE_TURN_DISPATCH;
  v53c1_snapshot.current_segment=0U;
  step_ms=now;phase_ms=now;initial_gyro_rad=gyro_heading_rad;
  v53c1_snapshot.run_start_ms=now;
  v53c1_snapshot.run_stop_ms=0U;
  v53c1_snapshot.run_elapsed_ms=0U;
  v53c1_snapshot.last_completed_waypoint=0U;
  v53c1_snapshot.failed_segment_one_based=0U;
  v53c1_snapshot.failure_motion_reason=0U;
  v53c1_snapshot.segment_started_ms[0]=now;
  return 1U;
#else
  (void)now;(void)gyro_heading_rad;return 0U;
#endif
}
uint8_t V53C1_PreparePose(const MotionRuntime *m,float x,float y,float map_heading_offset,float scale){
#if ROBOT_V53C1_EXECUTE_ENABLE
  const uint8_t k=v53c1_snapshot.current_segment;
  /* W0->W1 and W1->W2 are fixed reference legs. Only correct at a
   * settled, not-yet-dispatched leg from W2 onward. */
  if(v53c1_snapshot.state!=V53C1_RUNNING||v53c1_snapshot.phase!=C1_PHASE_TURN_DISPATCH||
     k<2U||k>=v53c1_snapshot.segment_count||
     (v53c1_snapshot.pose_corrected_mask&(1UL<<k))||
     (m->state!=MOTION_READY&&(m->state!=MOTION_DONE||m->settled_samples<ROBOT_MOTION_SETTLE_SAMPLES))||
     !m->armed||!isfinite(x)||!isfinite(y)||!isfinite(map_heading_offset)||
     !isfinite(scale)||scale<0.4f||scale>1.5f)return 0U;
  ArenaCell a=v53c_fixed_route.waypoints[k],b=v53c_fixed_route.waypoints[k+1U];
  const float ax=(a.x+.5f)*C1_CELL_MM,ay=(23.5f-a.y)*C1_CELL_MM;
  const float bx=(b.x+.5f)*C1_CELL_MM,by=(23.5f-b.y)*C1_CELL_MM;
  const float err=RobotMath_NormMm(x-ax,y-ay);
  if(err>ROBOT_R1661_POSE_START_TOL_MM)return 0U;
  const float prior_h=(v53c1_snapshot.target_heading_deg[k]+map_heading_offset)/C1_RAD_TO_DEG;
  const float prior_l=v53c1_snapshot.target_distance_mm[k]*scale;
  const uint8_t prior_safe=Arena_WorldSegmentClear(x,y,x+prior_l*cosf(prior_h),y+prior_l*sinf(prior_h));
  if(!Arena_WorldSegmentClear(x,y,bx,by))return prior_safe?0U:2U;
  const float length=RobotMath_NormMm(bx-x,by-y)/scale;
  const float heading=wrap_deg(atan2f(by-y,bx-x)*C1_RAD_TO_DEG-map_heading_offset);
  const float dl=length-v53c1_snapshot.target_distance_mm[k];
  const float dh=wrap_deg(heading-v53c1_snapshot.target_heading_deg[k]);
  if(!isfinite(length)||length<=0||length>ROBOT_MOTION_FORWARD_MAX_MM||
     fabsf(dl)>ROBOT_R1661_POSE_DISTANCE_DELTA_MM||fabsf(dh)>ROBOT_R1661_POSE_HEADING_DELTA_DEG)return prior_safe?0U:2U;
  /* Absolute waypoint coordinates remain immutable. Only the pending
   * turn/forward target changes, not encoder history or map. */
  v53c1_snapshot.target_heading_deg[k]=heading;
  v53c1_snapshot.target_distance_mm[k]=length;
  v53c1_snapshot.pose_delta_mm=dl;v53c1_snapshot.pose_delta_deg=dh;
  v53c1_snapshot.pose_corrected_mask|=1UL<<k;
  return 1U;
#else
  (void)m;(void)x;(void)y;(void)map_heading_offset;(void)scale;return 0U;
#endif
}
void V53C1_RecoveryAdvanceClocks(uint32_t elapsed){
#if ROBOT_V53C1_EXECUTE_ENABLE
  phase_ms+=elapsed;
  if(dispatch_reject_active)first_dispatch_reject_ms+=elapsed;
  if(front_wait_active)front_wait_since_ms+=elapsed;
  front_clear_since_ms=0; /* no stale clearance across recovery */
#else
  (void)elapsed;
#endif
}
void V53C1_RecoveryAbort(uint32_t now,MotionRuntime *m,uint8_t reason){
#if ROBOT_V53C1_EXECUTE_ENABLE
  if(v53c1_snapshot.state==V53C1_RUNNING)abort_route(reason,now,m,0);
  else if(v53c1_snapshot.state==V53C1_EXITING||v53c1_snapshot.state==V53C1_STAGING_REACHED){
    v53c1_snapshot.state=V53C1_ABORT;v53c1_snapshot.reason=reason;
    v53c1_snapshot.failure_motion_kind=m->kind;
    v53c1_snapshot.failure_motion_reason=m->reason;
    v53c1_snapshot.failure_travel_mm=m->travel_mm;
    v53c1_snapshot.failure_turn_deg=m->actual_deg;
    v53c1_snapshot.run_stop_ms=now;
    v53c1_snapshot.run_elapsed_ms=now-v53c1_snapshot.run_start_ms;
    v53c1_snapshot.stop_count++;
  }
#else
  (void)now;(void)m;(void)reason;
#endif
}
void V53C1_Update(uint32_t now,MotionRuntime *motion,uint8_t sw2,uint8_t ir,
 uint8_t gyro_ok,uint8_t front_valid,uint8_t nav_decision,float gyro_heading_rad,
 uint8_t (*request_turn)(float),uint8_t (*request_forward)(float,float),
 void (*emergency_stop)(void)){
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U && ROBOT_MOTION_OUTPUT_ENABLE == 1U && ROBOT_V53C1_START_ALIGNMENT_CONFIRMED == 1U
  if(v53c1_snapshot.state!=V53C1_RUNNING)return;
  if(!motion||!request_turn||!request_forward||!emergency_stop){
    abort_route(V53C1_REQUEST_REJECTED,now,motion,emergency_stop);return;
  }
  if(sw2){abort_route(V53C1_SW2,now,motion,emergency_stop);return;}
  if(ir||!gyro_ok||!isfinite(gyro_heading_rad)){
    abort_route(V53C1_SENSOR,now,motion,emergency_stop);return;
  }
  if(Arena_GetRevision()!=v53c1_snapshot.map_revision){
    abort_route(V53C1_ROUTE_CHANGED,now,motion,emergency_stop);return;
  }
  /* Front ToF / HOLD supervision for running motion is already enforced by
   * MotionRuntime_Update. Do NOT bypass it here. During the pause, reject
   * dispatch when front data is invalid or clearance is not established. */
  v53c1_snapshot.run_elapsed_ms=(uint32_t)(now-v53c1_snapshot.run_start_ms);
  uint8_t i=v53c1_snapshot.current_segment;
  if(i>=v53c1_snapshot.segment_count){abort_route(V53C1_BAD_ROUTE,now,motion,emergency_stop);return;}
  switch(v53c1_snapshot.phase){
#if ROBOT_R164_ENTRY_ENABLE
  case C1_ENTRY_DISPATCH:
    if(!front_allows_dispatch(now,front_valid,nav_decision,motion,emergency_stop))return;
    motion->speed_cap_rpm=ROBOT_R164_GATE_RPM;
    if(!request_forward(ROBOT_R164_ENTRY_ENCODER_MM,initial_gyro_rad)){
      retry_or_abort(now,motion,emergency_stop);return;
    }
    dispatch_cleared();v53c1_snapshot.dispatch_count++;v53c1_snapshot.phase=C1_ENTRY_WAIT;
    phase_ms=now;break;
  case C1_ENTRY_WAIT:
    if(motion->state==MOTION_ABORT){abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;}
    if(motion->state==MOTION_DONE){
      if(motion->kind!=MOTION_FORWARD||motion->reason!=MOTION_REACHED){abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;}
      v53c1_snapshot.phase=C1_ENTRY_SETTLE;phase_ms=now;
    }
    break;
  case C1_ENTRY_SETTLE:
    if(!wheels_settled(now,motion,emergency_stop))break;
    if(fabsf(wrap_deg((gyro_heading_rad-initial_gyro_rad)*C1_RAD_TO_DEG))>ROBOT_R164_GATE_HEADING_TOL_DEG){
      abort_route(V53C1_ENTRY_POSE,now,motion,emergency_stop);return;
    }
#if R163_PROFILE_VERIFIED
    /* Measured scale must put the whole body inside the arena before yaw. */
    if(motion->travel_mm*R163_PHYSICAL_PER_ENCODER<116.0f||
       motion->travel_mm*R163_PHYSICAL_PER_ENCODER>140.0f){
      abort_route(V53C1_ENTRY_POSE,now,motion,emergency_stop);return;
    }
#endif
    motion->speed_cap_rpm=0;
    v53c1_snapshot.phase=C1_PHASE_TURN_DISPATCH;step_ms=now;phase_ms=now;
    v53c1_snapshot.segment_started_ms[0]=now;
    break;
#endif
  case C1_PHASE_TURN_DISPATCH:
    if(!front_allows_dispatch(now,front_valid,nav_decision,motion,emergency_stop))return;
    if(RoutePlan_Validate(&v53c_fixed_route)!=V53_ROUTE_READY){
      abort_route(V53C1_ROUTE_CHANGED,now,motion,emergency_stop);return;
    }
    /* Recompute the remaining signed turn from measured gyro heading,
     * not from the previous waypoint's ideal heading. This avoids
     * accumulating turn tolerance over multiple segments. */
    const float command=heading_error_deg(i,gyro_heading_rad);
    if(!isfinite(command)){
      abort_route(V53C1_SENSOR,now,motion,emergency_stop);return;
    }
    v53c1_snapshot.commanded_turn_deg[i]=command;
    if(fabsf(command)<ROBOT_MOTION_TURN_MIN_DEG){
      dispatch_cleared();
      v53c1_snapshot.phase=C1_PHASE_FORWARD_DISPATCH;phase_ms=now;break;
    }
    if(!request_turn(command)){
      retry_or_abort(now,motion,emergency_stop);return;
    }
    dispatch_cleared();
    v53c1_snapshot.segment_status[i]=V53C1_SEG_EXECUTING;
    v53c1_snapshot.dispatch_count++;
    v53c1_snapshot.phase=C1_PHASE_TURN_WAIT;
    break;
  case C1_PHASE_TURN_WAIT:
    if(motion->state!=MOTION_RUNNING && motion->state!=MOTION_DONE && motion->state!=MOTION_HOLD){
      abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;
    }
    if(motion->state==MOTION_DONE && (motion->kind!=MOTION_TURN || motion->reason!=MOTION_REACHED)){
      abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;
    }
    if(motion->state==MOTION_DONE){
      v53c1_snapshot.phase=C1_PHASE_TURN_PAUSE;phase_ms=now;
    }
    break;
  case C1_PHASE_TURN_PAUSE:
    if(wheels_settled(now,motion,emergency_stop)){
      v53c1_snapshot.actual_turn_deg[i]=motion->actual_deg;
      v53c1_snapshot.peak_pwm_left[i]=motion->peak_left;
      v53c1_snapshot.peak_pwm_right[i]=motion->peak_right;
      v53c1_snapshot.phase=C1_PHASE_FORWARD_DISPATCH;phase_ms=now;
    }
    break;
  case C1_PHASE_FORWARD_DISPATCH:
    if(!front_allows_dispatch(now,front_valid,nav_decision,motion,emergency_stop))return;
    if(RoutePlan_Validate(&v53c_fixed_route)!=V53_ROUTE_READY){
      abort_route(V53C1_ROUTE_CHANGED,now,motion,emergency_stop);return;
    }
    const float heading_target=gyro_heading_rad+
        heading_error_deg(i,gyro_heading_rad)/C1_RAD_TO_DEG;
    if(!request_forward(v53c1_snapshot.target_distance_mm[i],heading_target)){
      retry_or_abort(now,motion,emergency_stop);return;
    }
    dispatch_cleared();
    v53c1_snapshot.segment_status[i]=V53C1_SEG_EXECUTING;
    v53c1_snapshot.dispatch_count++;
    v53c1_snapshot.phase=C1_PHASE_FORWARD_WAIT;
    break;
  case C1_PHASE_FORWARD_WAIT:
    if(motion->state!=MOTION_RUNNING && motion->state!=MOTION_DONE && motion->state!=MOTION_HOLD){
      abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;
    }
    if(motion->state==MOTION_DONE && (motion->kind!=MOTION_FORWARD || motion->reason!=MOTION_REACHED)){
      abort_route(V53C1_MOTION_ABORT,now,motion,emergency_stop);return;
    }
    if(motion->state==MOTION_DONE){
      v53c1_snapshot.phase=C1_PHASE_FORWARD_PAUSE;phase_ms=now;
    }
    break;
  case C1_PHASE_FORWARD_PAUSE:
    if(!wheels_settled(now,motion,emergency_stop))break;
    v53c1_snapshot.actual_distance_mm[i]=motion->travel_mm;
    v53c1_snapshot.encoder_left[i]=motion->ticks_left;
    v53c1_snapshot.encoder_right[i]=motion->ticks_right;
    if(abs(motion->peak_left)>abs(v53c1_snapshot.peak_pwm_left[i]))v53c1_snapshot.peak_pwm_left[i]=motion->peak_left;
    if(abs(motion->peak_right)>abs(v53c1_snapshot.peak_pwm_right[i]))v53c1_snapshot.peak_pwm_right[i]=motion->peak_right;
    v53c1_snapshot.segment_duration_ms[i]=(uint32_t)(now-step_ms);
    v53c1_snapshot.segment_status[i]=V53C1_SEG_PASS;
    v53c1_snapshot.completed_segments++;
    v53c1_snapshot.last_completed_waypoint=(uint8_t)(i+1U);
    /* D1: first physical session may run only a bounded prefix.  The
     * completion latch is distinct from final staging/goal acceptance.
     * MotionRuntime is already DONE with PWM zero before reaching here. */
    if(v53c1_snapshot.current_segment+1U>=ROBOT_V53D1_MAX_SEGMENTS &&
       v53c1_snapshot.current_segment+1U<v53c1_snapshot.segment_count){
      v53c1_snapshot.state=V53C1_LIMIT_REACHED;
      v53c1_snapshot.run_stop_ms=now;
      v53c1_snapshot.run_elapsed_ms=(uint32_t)(now-v53c1_snapshot.run_start_ms);
      v53c1_snapshot.phase=0U;
    }else if(v53c1_snapshot.current_segment+1U==v53c1_snapshot.segment_count){
      v53c1_snapshot.state=V53C1_STAGING_REACHED;
      v53c1_snapshot.run_stop_ms=now;
      v53c1_snapshot.run_elapsed_ms=(uint32_t)(now-v53c1_snapshot.run_start_ms);
      v53c1_snapshot.phase=0U;
    }else{
      v53c1_snapshot.current_segment++;
      v53c1_snapshot.phase=C1_PHASE_TURN_DISPATCH;
      step_ms=now;phase_ms=now;
      v53c1_snapshot.segment_started_ms[v53c1_snapshot.current_segment]=now;
    }
    break;
  default:abort_route(V53C1_BAD_ROUTE,now,motion,emergency_stop);break;
  }
#else
  (void)now;(void)motion;(void)sw2;(void)ir;(void)gyro_ok;
  (void)front_valid;(void)nav_decision;(void)gyro_heading_rad;(void)request_turn;
  (void)request_forward;(void)emergency_stop;
#endif
}
