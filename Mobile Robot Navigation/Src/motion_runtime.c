#include "motion_runtime.h"
#include "robot_config.h"
#include "motor_control.h"
#include "navigation_safety.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#define RAD_TO_DEG 57.295779513f
#define MM_PER_TICK_LEFT ((6.283185307179586f*ROBOT_WHEEL_RADIUS_M*1000.0f)/ROBOT_ENCODER_LEFT_CPR)
#define MM_PER_TICK_RIGHT ((6.283185307179586f*ROBOT_WHEEL_RADIUS_M*1000.0f)/ROBOT_ENCODER_RIGHT_CPR)
static void stop_motion(MotionRuntime *m,uint8_t reason,uint32_t now)
{
  MotorControl_Stop();
  if(m->state==MOTION_RUNNING || m->state==MOTION_HOLD){
    m->reason=reason;
    m->state=(reason==MOTION_REACHED)?MOTION_DONE:MOTION_ABORT;
    if(reason==MOTION_REACHED)m->completed++;else m->aborts++;
    m->prev_left=m->start_left+m->ticks_left;
    m->prev_right=m->start_right+m->ticks_right;
    m->pi_ms=now;
    m->settled_samples=0U;
    m->stop_ms=now;
  }
  m->pwm_left=0;m->pwm_right=0;
  m->target_left_rpm=0.0f;m->target_right_rpm=0.0f;
}
void MotionRuntime_Init(MotionRuntime *m){memset(m,0,sizeof(*m));MotorControl_Stop();}
void MotionRuntime_Arm(MotionRuntime *m)
{
  /* SW1 arms an idle session but never starts the wheels. */
  if(m->state==MOTION_IDLE){m->armed=1U;m->state=MOTION_READY;}
}
void MotionRuntime_Emergency(MotionRuntime *m,uint32_t now)
{
  if(m->state==MOTION_RUNNING)stop_motion(m,MOTION_SW2,now);
  else MotorControl_Stop();
  m->armed=0U;m->state=MOTION_ABORT;m->reason=MOTION_SW2;m->stop_ms=now;
}
static uint8_t begin(MotionRuntime *m,uint8_t kind,float target,uint32_t now,
                     float heading,int32_t left,int32_t right)
{
  if(!m->armed || (m->state!=MOTION_READY && m->state!=MOTION_DONE) || !isfinite(heading)||!isfinite(target))return 0U;
  if(m->state==MOTION_DONE && m->settled_samples<ROBOT_MOTION_SETTLE_SAMPLES)return 0U;
  if(kind==MOTION_TURN && (fabsf(target)<ROBOT_MOTION_TURN_MIN_DEG||fabsf(target)>ROBOT_MOTION_TURN_MAX_DEG))return 0U;
  if(kind==MOTION_FORWARD && (target<=0.0f||target>ROBOT_MOTION_FORWARD_MAX_MM))return 0U;
  MotorControl_Stop();WheelSpeedPI_Reset(&m->pi_left);WheelSpeedPI_Reset(&m->pi_right);
  m->kind=kind;m->state=MOTION_RUNNING;m->reason=MOTION_OK;
  m->path_active=0U;
  m->settled_samples=0U;m->turn_stage=0U;m->turn_stage_age=0U;
  m->hold_total_ms=0U;m->sensor_pause_total_ms=0U;
  m->since_ms=now;m->pi_ms=now;m->stall_ms=now;
  m->start_left=left;m->start_right=right;m->prev_left=left;m->prev_right=right;
  m->stall_left=left;m->stall_right=right;m->start_heading=heading;
  m->target_deg=(kind==MOTION_TURN)?target:0.0f;
  m->target_mm=(kind==MOTION_FORWARD)?target:0.0f;
  m->actual_deg=0.0f;m->travel_mm=0.0f;
  m->ticks_left=0;m->ticks_right=0;
  m->pwm_left=0;m->pwm_right=0;m->peak_left=0;m->peak_right=0;
  m->measured_left_rpm=0;m->measured_right_rpm=0;
  if(kind==MOTION_FORWARD){MotionController_BeginDistance(&m->forward_controller,target);}
  return 1U;
}
uint8_t MotionRuntime_BeginTurn(MotionRuntime *m,float degrees,uint32_t now,
                               float heading,int32_t left,int32_t right)
{return begin(m,MOTION_TURN,degrees,now,heading,left,right);}
uint8_t MotionRuntime_BeginForward(MotionRuntime *m,float mm,uint32_t now,
                                  float heading,float target_heading,
                                  int32_t left,int32_t right)
{
  if(!isfinite(target_heading) ||
     !begin(m,MOTION_FORWARD,mm,now,heading,left,right))return 0U;
  m->forward_heading=target_heading;
  return 1U;
}
uint8_t MotionRuntime_BeginPath(MotionRuntime *m,float mm,uint32_t now,
                               float heading,int32_t left,int32_t right)
{
  if(!isfinite(mm)||mm<=0.0f||!begin(m,MOTION_FORWARD,1.0f,now,heading,left,right))return 0U;
  m->path_active=1U;
  m->path_left_rpm=m->path_right_rpm=0.0f;
  m->target_mm=mm;
  return 1U;
}
static void stop_if_failed(MotionRuntime *m,uint8_t reason,uint32_t now)
{stop_motion(m,reason,now);}
static void sample_wheel_speed(MotionRuntime *m,uint32_t now,uint32_t dt,
                               int32_t left,int32_t right)
{
  const int32_t dl=left-m->prev_left,dr=right-m->prev_right;
  m->prev_left=left;m->prev_right=right;m->pi_ms=now;
  m->measured_left_rpm=(float)dl*60000.0f/(ROBOT_ENCODER_LEFT_CPR*(float)dt);
  m->measured_right_rpm=(float)dr*60000.0f/(ROBOT_ENCODER_RIGHT_CPR*(float)dt);
}
static float ramp_rpm(float wanted,float previous,float start_rpm,float step)
{
  float limit=fmaxf(start_rpm,fabsf(previous)+step);
  return copysignf(fminf(fabsf(wanted),limit),wanted);
}
static void update_progress(MotionRuntime *m,float heading,int32_t left,int32_t right)
{
  m->ticks_left=left-m->start_left;
  m->ticks_right=right-m->start_right;
  m->actual_deg=(heading-m->start_heading)*RAD_TO_DEG;
  if(m->kind==MOTION_FORWARD)
    m->travel_mm=0.5f*((float)m->ticks_left*MM_PER_TICK_LEFT+
                       (float)m->ticks_right*MM_PER_TICK_RIGHT);
}
uint8_t MotionRuntime_PauseForReplan(MotionRuntime *m,uint32_t now,
                                    float heading_rad,int32_t left,int32_t right)
{
  if(!m||!m->armed||m->kind!=MOTION_FORWARD||
     (m->state!=MOTION_RUNNING && m->state!=MOTION_HOLD)||!isfinite(heading_rad))return 0U;
  update_progress(m,heading_rad,left,right);
  MotorControl_Stop();
  m->state=MOTION_DONE;m->reason=MOTION_REPLAN_PAUSE;
  m->path_active=0U;
  m->stop_ms=now;m->pi_ms=now;m->prev_left=left;m->prev_right=right;
  m->settled_samples=0U;m->clear_since_ms=0U;
  m->pwm_left=0;m->pwm_right=0;
  m->target_left_rpm=0.0f;m->target_right_rpm=0.0f;
  WheelSpeedPI_Reset(&m->pi_left);WheelSpeedPI_Reset(&m->pi_right);
  return 1U;
}
uint8_t MotionRuntime_ExtendForward(MotionRuntime *m,float cumulative_mm){
 if(!m||!m->armed||m->state!=MOTION_RUNNING||m->kind!=MOTION_FORWARD||
    m->path_active||m->forward_controller.reached||!isfinite(cumulative_mm)||
    cumulative_mm<=m->target_mm||cumulative_mm>ROBOT_MOTION_FORWARD_MAX_MM)return 0;
 m->target_mm=cumulative_mm;m->forward_controller.target_distance_mm=cumulative_mm;
 return 1;
}
uint8_t MotionRuntime_FinishAtGoal(MotionRuntime *m,uint32_t now,float heading_rad,int32_t left,int32_t right){
 if(!m||!m->armed||m->kind!=MOTION_FORWARD||
   (m->state!=MOTION_RUNNING&&m->state!=MOTION_HOLD)||!isfinite(heading_rad))return 0;
 update_progress(m,heading_rad,left,right);stop_motion(m,MOTION_REACHED,now);return 1;
}
uint8_t MotionRuntime_PauseSensor(MotionRuntime *m,uint32_t now,float heading,int32_t left,int32_t right)
{
  if(!m->armed||!isfinite(heading)||(m->state!=MOTION_RUNNING&&m->state!=MOTION_HOLD&&
     m->state!=MOTION_READY&&m->state!=MOTION_DONE))return 0U;
  m->sensor_previous_state=m->state;m->sensor_pause_ms=now;
  if(m->state!=MOTION_READY)update_progress(m,heading,left,right);
  MotorControl_Stop();m->state=MOTION_RECOVERY;
  m->pwm_left=m->pwm_right=0;m->target_left_rpm=m->target_right_rpm=0;
  m->settled_samples=0;
  WheelSpeedPI_Reset(&m->pi_left);WheelSpeedPI_Reset(&m->pi_right);
  return 1U;
}
uint8_t MotionRuntime_ResumeSensor(MotionRuntime *m,uint32_t now,float heading,int32_t left,int32_t right)
{
  if(!m->armed||m->state!=MOTION_RECOVERY||!isfinite(heading))return 0U;
  const uint32_t elapsed=now-m->sensor_pause_ms;
  m->state=m->sensor_previous_state;
  if(m->state!=MOTION_READY)update_progress(m,heading,left,right);
  if(m->state==MOTION_RUNNING||m->state==MOTION_HOLD)m->sensor_pause_total_ms+=elapsed;
  if(m->state==MOTION_HOLD)m->hold_since_ms+=elapsed;
  m->clear_since_ms=0;m->pi_ms=m->stall_ms=now;
  m->prev_left=m->stall_left=left;m->prev_right=m->stall_right=right;
  m->measured_left_rpm=m->measured_right_rpm=0;
  m->settled_samples=0;
  /* A new PI ramp starts from zero. No motor command here. */
  return 1U;
}
void MotionRuntime_SensorFault(MotionRuntime *m,MotionReason reason,uint32_t now,
                               float heading_rad,int32_t left,int32_t right)
{
  if(m->state==MOTION_RECOVERY)m->state=m->sensor_previous_state;
  if(m->state==MOTION_RUNNING || m->state==MOTION_HOLD) {
    if(isfinite(heading_rad))update_progress(m,heading_rad,left,right);
    stop_motion(m,(uint8_t)reason,now);
  } else if(m->state==MOTION_READY || m->state==MOTION_DONE) {
    /* A route can fail while waiting between commands. Preserve the prior
     * command's progress but latch the actual fault for the route snapshot. */
    MotorControl_Stop();
    m->state=MOTION_ABORT;m->reason=(uint8_t)reason;m->stop_ms=now;
    m->pwm_left=0;m->pwm_right=0;m->target_left_rpm=0.0f;m->target_right_rpm=0.0f;
    m->aborts++;
  }
  m->armed=0U;
}
static __attribute__((noinline)) void settle_sample(MotionRuntime *m,uint32_t now,
                                           float heading,int32_t left,int32_t right)
{
  const uint32_t dt=now-m->pi_ms;
  if(dt<ROBOT_MOTION_PERIOD_MS)return;
  sample_wheel_speed(m,now,dt,left,right);
  update_progress(m,heading,left,right);
  if(dt<=100U && fabsf(m->measured_left_rpm)<=ROBOT_MOTION_SETTLE_MAX_RPM &&
     fabsf(m->measured_right_rpm)<=ROBOT_MOTION_SETTLE_MAX_RPM){
    if(m->settled_samples<ROBOT_MOTION_SETTLE_SAMPLES)m->settled_samples++;
  }else m->settled_samples=0U;
}
void MotionRuntime_Update(MotionRuntime *m,uint32_t now,uint8_t sw2,uint8_t ir,
 uint8_t tof_link_ok,uint8_t navigation_decision,uint8_t verified_pivot,
 uint8_t gyro_ok,uint32_t gyro_age,
 float heading_rad,int32_t left,int32_t right,uint32_t loop_gap)
{
  if(sw2){MotionRuntime_Emergency(m,now);return;}
#if ROBOT_CONTINUOUS_COURSE
  /* Range readings affect translation. A turn uses gyro, IR and link health. */
  if(m->kind==MOTION_TURN&&navigation_decision==NAV_CAUTION)navigation_decision=NAV_GO;
#endif
  if(m->state==MOTION_RECOVERY){
    MotorControl_Stop();
    if(ir)MotionRuntime_SensorFault(m,MOTION_IR,now,heading_rad,left,right);
    else if(m->sensor_previous_state!=MOTION_READY)update_progress(m,heading_rad,left,right);
    return;
  }
  if(m->state==MOTION_DONE){
    settle_sample(m,now,heading_rad,left,right);
    return;
  }
  if(m->state==MOTION_HOLD){
    MotorControl_Stop();
    if(ir){stop_if_failed(m,MOTION_IR,now);return;}
    if(!gyro_ok||gyro_age>ROBOT_MOTION_MAX_GYRO_AGE_MS||!isfinite(heading_rad)){
       stop_if_failed(m,MOTION_GYRO,now);return;
    }
    if(loop_gap>ROBOT_MOTION_MAX_LOOP_GAP_MS){stop_if_failed(m,MOTION_LOOP,now);return;}
    update_progress(m,heading_rad,left,right);
    const uint32_t held_ms=(uint32_t)(now-m->hold_since_ms);
    if(held_ms>=ROBOT_V51_HOLD_TIMEOUT_MS-m->hold_total_ms){
       stop_if_failed(m,MOTION_HOLD_TIMEOUT,now);return;
    }
    /* Continuous-course HOLD tracks link recovery. A near return permits
     * resuming at caution speed once packets become stable again. */
    const uint8_t pivot=m->kind==MOTION_TURN&&verified_pivot;
    if(tof_link_ok&&(navigation_decision==NAV_GO||
                     ((ROBOT_CONTINUOUS_COURSE||pivot)&&navigation_decision==NAV_CAUTION))){
      if(m->clear_since_ms==0U)m->clear_since_ms=now;
      const uint32_t confirm_ms=(ROBOT_CONTINUOUS_COURSE||pivot)?
        ROBOT_R162_PIVOT_RESUME_MS:ROBOT_V51_CLEAR_CONFIRM_MS;
      if((uint32_t)(now-m->clear_since_ms)>=confirm_ms){
        m->state=MOTION_RUNNING;m->resume_count++;
        m->hold_total_ms+=held_ms;
        m->pi_ms=now;m->prev_left=left;m->prev_right=right;
        m->stall_ms=now;m->stall_left=left;m->stall_right=right;
        WheelSpeedPI_Reset(&m->pi_left);WheelSpeedPI_Reset(&m->pi_right);
      }
    }else m->clear_since_ms=0U;
    return;
  }
  if(m->state!=MOTION_RUNNING)return;
  /* Check the boundary, gyro and packet health before driving PWM. */
  if(ir){stop_if_failed(m,MOTION_IR,now);return;}
  if(!gyro_ok||gyro_age>ROBOT_MOTION_MAX_GYRO_AGE_MS||!isfinite(heading_rad)){
    stop_if_failed(m,MOTION_GYRO,now);return;
  }
  if(loop_gap>ROBOT_MOTION_MAX_LOOP_GAP_MS){stop_if_failed(m,MOTION_LOOP,now);return;}
  if(!tof_link_ok || navigation_decision==NAV_HOLD){
    update_progress(m,heading_rad,left,right);
    m->state=MOTION_HOLD;m->hold_since_ms=now;m->clear_since_ms=0U;m->hold_count++;m->settled_samples=0U;
    m->target_left_rpm=0.0f;m->target_right_rpm=0.0f;
    m->pwm_left=0;m->pwm_right=0;MotorControl_Stop();return;
  }
  m->ticks_left=left-m->start_left;m->ticks_right=right-m->start_right;
  m->actual_deg=(heading_rad-m->start_heading)*RAD_TO_DEG;
  const uint32_t age=(uint32_t)(now-m->since_ms)-m->hold_total_ms-m->sensor_pause_total_ms;
  if(m->kind==MOTION_TURN){
    const float directed=(m->target_deg>0.0f)?m->actual_deg:-m->actual_deg;
    const float target=fabsf(m->target_deg);
    const float error=m->target_deg-m->actual_deg;
    const uint8_t stage=m->turn_stage;
    if(directed< -3.0f){stop_if_failed(m,MOTION_WRONG_DIRECTION,now);return;}
    uint32_t timeout=ROBOT_MOTION_TURN_TIMEOUT_MS;
#if ROBOT_CONTINUOUS_COURSE
    /* Detours can require a slow 180-degree turn at the planner speed cap. */
    if(target>60.0f)timeout+=(uint32_t)((target-60.0f)*90.0f);
#endif
    if(age>=timeout){stop_if_failed(m,MOTION_TIMEOUT,now);return;}
    if(stage==1U||stage==4U){
      /* Stay under the same safety gates while coasting. A pause does
       * not consume this active-time settle budget or authorize PWM. */
      settle_sample(m,now,heading_rad,left,right);
      if(m->settled_samples>=ROBOT_MOTION_SETTLE_SAMPLES){
        if(fabsf(error)<=ROBOT_R167_TURN_TOL_DEG){
          stop_motion(m,MOTION_REACHED,now);return;
        }
        /* One bounded reverse or same-direction trim, never repeated hunting.
         * The command origin and reported total angle stay unchanged. */
        if(stage==4U||fabsf(error)>ROBOT_R167_CORRECT_MAX_DEG){
          stop_if_failed(m,MOTION_HEADING,now);return;
        }
        m->turn_stage=error>0.0f?2U:3U;m->turn_stage_age=age;
        m->settled_samples=0U;
      }else if(age-m->turn_stage_age>=ROBOT_MOTION_SETTLE_TIMEOUT_MS)
        stop_if_failed(m,MOTION_SETTLE_TIMEOUT,now);
      return;
    }
    if((stage==0U&&directed>=target-ROBOT_R167_TURN_BRAKE_DEG)||
       (stage==2U&&error<=ROBOT_R167_TURN_BRAKE_DEG)||
       (stage==3U&&error>=-ROBOT_R167_TURN_BRAKE_DEG)){
      MotorControl_Stop();m->pwm_left=m->pwm_right=0;
      m->target_left_rpm=m->target_right_rpm=0.0f;
      m->turn_stage=stage==0U?1U:4U;m->turn_stage_age=age;
      m->settled_samples=0U;m->pi_ms=now;m->prev_left=left;m->prev_right=right;
      WheelSpeedPI_Reset(&m->pi_left);WheelSpeedPI_Reset(&m->pi_right);
      return;
    }
    if((stage==0U&&age>=ROBOT_MOTION_NO_TURN_MS&&fabsf(m->actual_deg)<1.0f)||
       (stage!=0U&&age-m->turn_stage_age>=ROBOT_R167_CORRECT_TIMEOUT_MS)){
      stop_if_failed(m,MOTION_NO_PROGRESS,now);return;}

  }else if(m->kind==MOTION_FORWARD){
    if(m->path_active){
      update_progress(m,heading_rad,left,right);
      if(age>=180000U){stop_if_failed(m,MOTION_TIMEOUT,now);return;}
    }else{
      float l_m=(float)m->ticks_left*MM_PER_TICK_LEFT*0.001f;
      float r_m=(float)m->ticks_right*MM_PER_TICK_RIGHT*0.001f;
      const float heading_error=heading_rad-m->forward_heading;
      MotionController_Update(&m->forward_controller,l_m,r_m,heading_error);
      m->travel_mm=m->forward_controller.distance_mm;
      if(m->forward_controller.reached){stop_motion(m,MOTION_REACHED,now);return;}
      if(fabsf(heading_error)*RAD_TO_DEG>ROBOT_V431_MAX_FORWARD_HEADING_DEG){
        stop_if_failed(m,MOTION_HEADING,now);return;}
      if(age>=ROBOT_MOTION_FORWARD_TIMEOUT_MS){stop_if_failed(m,MOTION_TIMEOUT,now);return;}
    }
    if((uint32_t)(now-m->stall_ms)>=ROBOT_V431_STALL_WINDOW_MS){
      int32_t dl=left-m->stall_left,dr=right-m->stall_right;
      if((abs(m->pwm_left)>=ROBOT_V431_STALL_PWM_THRESHOLD && labs(dl)<ROBOT_V431_STALL_MIN_TICKS) ||
         (abs(m->pwm_right)>=ROBOT_V431_STALL_PWM_THRESHOLD && labs(dr)<ROBOT_V431_STALL_MIN_TICKS)){
        stop_if_failed(m,MOTION_STALL,now);return;
      }
      m->stall_ms=now;m->stall_left=left;m->stall_right=right;
    }
  }else{stop_if_failed(m,MOTION_BAD_REQUEST,now);return;}
  const uint32_t dt=(uint32_t)(now-m->pi_ms);
  if(dt>=ROBOT_MOTION_PERIOD_MS){
    if(dt>100U){stop_if_failed(m,MOTION_LOOP,now);return;}
    sample_wheel_speed(m,now,dt,left,right);
    const float dt_s=(float)dt/1000.0f;
    float rpm_l=0.0f,rpm_r=0.0f;
    float start_rpm=ROBOT_V431_APPROACH_MIN_RPM;
    float pwm_floor=ROBOT_V431_PWM_FLOOR_PERMILLE;
    if(m->kind==MOTION_TURN){
      start_rpm=ROBOT_V432_TURN_MIN_RPM;
      pwm_floor=ROBOT_V432_TURN_PWM_FLOOR_PERMILLE;
      float directed=m->target_deg<0.0f?-m->actual_deg:m->actual_deg;
      float remaining_rad=(fabsf(m->target_deg)-directed)/RAD_TO_DEG;
      float rpm;
      if(m->turn_stage==0U){
        rpm=ROBOT_R167_TURN_RPM*remaining_rad/ROBOT_V432_TURN_DECEL_RAD;
        if(rpm<ROBOT_V432_TURN_MIN_RPM)rpm=ROBOT_V432_TURN_MIN_RPM;
        if(rpm>ROBOT_R167_TURN_RPM)rpm=ROBOT_R167_TURN_RPM;
        if(m->target_deg<0.0f)rpm=-rpm;
      }else{
        start_rpm=ROBOT_R167_CORRECT_RPM;
        pwm_floor*=ROBOT_R167_CORRECT_RPM/ROBOT_V432_TURN_MIN_RPM;
        rpm=m->turn_stage==2U?start_rpm:-start_rpm;
      }
      rpm_l=-rpm;rpm_r=rpm;
    }else if(m->path_active){
      rpm_l=m->path_left_rpm;
      rpm_r=m->path_right_rpm;
    }else{
      rpm_l=m->forward_controller.target_left_rpm;
      rpm_r=m->forward_controller.target_right_rpm;
    }
    if(m->kind==MOTION_FORWARD){
      float cap=ROBOT_V43_CRUISE_RPM;
      if(navigation_decision==NAV_CAUTION)cap=fminf(cap,ROBOT_MOTION_CAUTION_RPM);
      if(m->speed_cap_rpm>0.0f)cap=fminf(cap,m->speed_cap_rpm);
      /* Scale the pair together so a speed cap preserves steering. */
      float peak=fmaxf(rpm_l,rpm_r);
      if(peak>cap){
        float scale=cap/peak;
        rpm_l*=scale;rpm_r*=scale;
      }
      if(!m->path_active&&navigation_decision==NAV_CAUTION)
        pwm_floor*=ROBOT_MOTION_CAUTION_RPM/start_rpm;
      start_rpm=fminf(start_rpm,cap);
    }else{
      if(navigation_decision==NAV_CAUTION){
        rpm_l=copysignf(fminf(fabsf(rpm_l),ROBOT_MOTION_CAUTION_RPM),rpm_l);
        rpm_r=copysignf(fminf(fabsf(rpm_r),ROBOT_MOTION_CAUTION_RPM),rpm_r);
        pwm_floor*=ROBOT_MOTION_CAUTION_RPM/start_rpm;
        start_rpm=ROBOT_MOTION_CAUTION_RPM;
      }
      if(m->speed_cap_rpm>0.0f){
        rpm_l=copysignf(fminf(fabsf(rpm_l),m->speed_cap_rpm),rpm_l);
        rpm_r=copysignf(fminf(fabsf(rpm_r),m->speed_cap_rpm),rpm_r);
        start_rpm=fminf(start_rpm,m->speed_cap_rpm);
      }
    }
    const float step=(m->kind==MOTION_TURN?ROBOT_R167_TURN_RAMP_RPM_S:ROBOT_MOTION_RPM_RAMP_PER_S)*dt_s;
    rpm_l=ramp_rpm(rpm_l,m->target_left_rpm,start_rpm,step);
    rpm_r=ramp_rpm(rpm_r,m->target_right_rpm,start_rpm,step);
    m->target_left_rpm=rpm_l;m->target_right_rpm=rpm_r;
    WheelSpeedPI_Update(&m->pi_left,rpm_l,m->measured_left_rpm,dt_s,pwm_floor);
    WheelSpeedPI_Update(&m->pi_right,rpm_r,m->measured_right_rpm,dt_s,pwm_floor);
    const int16_t pl=m->pi_left.pwm,pr=m->pi_right.pwm;
    const uint8_t changed=(uint8_t)(pl!=m->pwm_left || pr!=m->pwm_right);
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
    if(changed && !MotorControl_SetDuty(pl,pr)){
      stop_if_failed(m,MOTION_MOTOR_REJECT,now);return;
    }
#else
    (void)changed;
#endif
    m->pwm_left=pl;m->pwm_right=pr;
    if(abs(pl)>abs(m->peak_left))m->peak_left=pl;
    if(abs(pr)>abs(m->peak_right))m->peak_right=pr;
    m->pi_updates++;
  }
}
