#include "robot_app.h"
#include "robot_config.h"
#include "v53c_fixed_course.h"
#include "v53c1_route_executor.h"
#include "d1_start_latch.h"
#include "motor_control.h"
#include "motion_runtime.h"
#include "odometry.h"
#include "r162_dynamic.h"
#include "continuous_course.h"
#include "r164_terminal.h"
#include "sensor_fusion.h"
#include "sensor_quality.h"
#include "navigation_safety.h"
#include "laser_backend.h"
#include "vl53l0x_stm32_hal_port.h"
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "r14_telemetry.h"
#include "r15_i2c_recovery.h"
#include "r15_gyro_guard.h"
#include <math.h>
#include "robot_math.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
RobotTelemetry robot_telemetry;
static uint16_t prev_l,prev_r,odo_prev_l,odo_prev_r;
static uint32_t t_odo,t_imu,t_tof,t_gyro_sample;
static int16_t gyro_offset_raw;
static float gyro_z;
static uint8_t imu_count,tof_turn,gyro_config_ok;
static uint32_t tof_last_good_ms[3];
static NavigationSafety nav_safety;
static MotionRuntime motion_runtime;
static uint32_t last_loop_ms,last_motion_update_ms;
static R15GyroGuard gyro_guard;
static R15Calibration gyro_calibration;
static uint32_t r15_state_since,r15_still_since,r15_cal_sample_ms,r15_verify_since;
static uint32_t r15_verify_base_count,r15_tof_packet_ms[3];
static uint32_t r15_guard_ms;
static uint16_t r15_still_l,r15_still_r,r15_gyro_l,r15_gyro_r;
static uint8_t r15_attempt,r15_tof_slot,r15_have_gyro_encoder,r15_verify_good;
static uint16_t recovery_ref_l,recovery_ref_r;
static uint32_t recovery_clear_since,recovery_imu_since,recovery_blocked_since;
static uint8_t r15_tof_retry;
static uint8_t recovery_active,fast_recovery,fast_fault_hint;
static float control_raw_offset;
static float control_heading(void){return robot_telemetry.heading_fused_total_rad;}
static uint8_t mission_active(void){
 return v53c1_snapshot.state==V53C1_RUNNING||v53c1_snapshot.state==V53C1_EXITING||
        (v53c1_snapshot.state==V53C1_STAGING_REACHED&&motion_runtime.armed);
}
static void r15_begin_recovery(R15SensorCause cause,uint32_t now);
static const uint8_t r15_addresses[3]={0x30,0x31,0x32};
#define R15_RAD_TO_DEG 57.295779513f
enum {R15_RESULT_MPU_CONFIG=5,R15_RESULT_TOF_INIT=6,R15_RESULT_CAL_QUALITY=7,
      R15_RESULT_VERIFY=8,R15_RESULT_STILL_TIMEOUT=9,R15_RESULT_CAL_IO=10,
      R15_RESULT_CAL_MOVED=11,R1662_RESULT_TOF_PACKETS=12};

static uint32_t gyro_age(uint32_t now)
{
  return t_gyro_sample?(uint32_t)(now-t_gyro_sample):UINT32_MAX;
}
static uint8_t sensors_ready(void)
{
  return (uint8_t)(robot_telemetry.r15.state==R15_SENSOR_READY &&
                   robot_telemetry.r15.gyro_trusted && robot_telemetry.mpu_online &&
                   gyro_guard.fault==R15_GYRO_OK);
}
/* PC13 onboard LED is assumed active-low. Set this to GPIO_PIN_SET
 * for a board with an active-high LED. */
#define R17_LED_ON GPIO_PIN_RESET
#define R17_LED_OFF ((R17_LED_ON==GPIO_PIN_RESET)?GPIO_PIN_SET:GPIO_PIN_RESET)

static void status_led_init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,R17_LED_OFF);
  GPIO_InitTypeDef led={.Pin=GPIO_PIN_13,.Mode=GPIO_MODE_OUTPUT_PP,
                       .Pull=GPIO_NOPULL,.Speed=GPIO_SPEED_FREQ_LOW};
  HAL_GPIO_Init(GPIOC,&led);
}

static void status_led_update(void)
{
  uint8_t on=sensors_ready();
  if(on&&d1_start_snapshot.countdown_active){
    on=(uint8_t)(((d1_start_snapshot.countdown_ms/125U)&1U)!=0U);
  }
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,on?R17_LED_ON:R17_LED_OFF);
}
static uint8_t sampling_allowed(void)
{
  return (uint8_t)(robot_telemetry.r15.state==R15_SENSOR_READY ||
                   robot_telemetry.r15.state==R15_SENSOR_VERIFY);
}
static void r15_i2c_failure(uint8_t source)
{
  R15SensorDiagnostics *d=&robot_telemetry.r15;
  d->i2c_failures++;
  d->i2c_source=source;
  d->i2c_error=HAL_I2C_GetError(&hi2c1);
  d->i2c_error_mask|=d->i2c_error;
  d->i2c_state=(uint8_t)HAL_I2C_GetState(&hi2c1);
  d->i2c_lines=R15I2c_LineLevels();
  if(!(d->i2c_lines&1U))d->i2c_fault_class=4U;
  else if(!(d->i2c_lines&2U))d->i2c_fault_class=3U;
  else if(d->i2c_error&HAL_I2C_WRONG_START)d->i2c_fault_class=5U;
  else if(d->i2c_error&HAL_I2C_ERROR_TIMEOUT)d->i2c_fault_class=2U;
  else if(d->i2c_error&HAL_I2C_ERROR_AF)d->i2c_fault_class=1U;
  else d->i2c_fault_class=6U;
}
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U && !ROBOT_CONTINUOUS_COURSE
static void V53C1_EmergencyStop(void)
{
  /* A fault already latched by the runtime must survive route cleanup. */
  if(motion_runtime.state==MOTION_ABORT){
    MotorControl_Stop();motion_runtime.armed=0U;
  }else MotionRuntime_Emergency(&motion_runtime,HAL_GetTick());
}
#endif
static uint8_t imu_read(uint8_t reg,uint8_t *out,uint16_t n)
{
  if(HAL_I2C_Mem_Read(&hi2c1,(0x68U<<1),reg,I2C_MEMADD_SIZE_8BIT,out,n,ROBOT_R166_IMU_TIMEOUT_MS)==HAL_OK)return 1U;
  r15_i2c_failure(1U);return 0U;
}
static uint8_t imu_write(uint8_t reg,uint8_t val)
{
  if(HAL_I2C_Mem_Write(&hi2c1,(0x68U<<1),reg,I2C_MEMADD_SIZE_8BIT,&val,1,ROBOT_R166_IMU_TIMEOUT_MS)==HAL_OK)return 1U;
  r15_i2c_failure(2U);return 0U;
}
/* Share register checks between full and fast recovery. Keep the same
 * WHO_AM_I, power/axis/filter/divider/scale validation and full write order. */
static uint8_t imu_verify_id(void)
{
  uint8_t who=0;
  if(!imu_read(0x75,&who,1))return 0U;
  if(who==0x68||who==0x70)return 1U;
  robot_telemetry.r15.i2c_fault_class=7U;return 0U;
}
static uint8_t imu_verify_scale(void)
{
  uint8_t scale=0xff;
  if(!imu_read(0x1B,&scale,1))return 0U;

  if((scale&0x18U)==0U)return 1U;
  robot_telemetry.r15.i2c_fault_class=7U;return 0U;
}
static uint8_t imu_verify_common(void)
{
  static const uint8_t check[][3]={
    {0x6B,0x47,0x01},{0x6C,0x07,0x00},{0x1A,0x07,0x03},{0x19,0xff,0x00}
  };
  for(uint8_t k=0;k<sizeof(check)/sizeof(check[0]);k++){
    uint8_t value=0xff;
    if(!imu_read(check[k][0],&value,1))return 0U;
    if((value&check[k][1])!=check[k][2]){
      robot_telemetry.r15.i2c_fault_class=7U;return 0U;
    }
  }
  return 1U;
}
static uint8_t imu_configure(void)
{
  static const uint8_t writes[][2]={{0x6B,0x01},{0x6C,0x00},{0x19,0x00},{0x1B,0x00}};
  gyro_config_ok=0U;
  if(!imu_verify_id())return 0U;
  for(uint8_t k=0;k<sizeof(writes)/sizeof(writes[0]);k++)
    if(!imu_write(writes[k][0],writes[k][1]))return 0U;
  if(!imu_verify_scale()||!imu_write(0x1A,0x03)||!imu_verify_common())return 0U;
  gyro_config_ok=1U;
  return 1U;
}
static uint8_t imu_verify_existing_config(void)
{
  gyro_config_ok=0U;
  if(!imu_verify_id()||!imu_verify_common()||!imu_verify_scale())return 0U;
  gyro_config_ok=1U;
  return 1U;
}
static void imu_sample(void)
{
  uint8_t b[2];
  if(imu_read(0x47,b,2)) {
    int16_t gz=(int16_t)(((uint16_t)b[0]<<8)|b[1]);
    robot_telemetry.gyro_raw_z=gz;
    
    gyro_z=(ROBOT_GYRO_SIGN*(float)(gz-gyro_offset_raw)*(0.01745329252f/131.0f)
            -ROBOT_GYRO_RESIDUAL_BIAS_RAD_S)*ROBOT_GYRO_SCALE;
    
    robot_telemetry.gyro_z_rads=gyro_z;
    const uint32_t now=HAL_GetTick();
    const uint16_t l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    const uint16_t r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    /* A late real sample cannot reconstruct yaw during an unobserved interval.
     * Reject a gap only when the route is active and wheels were driven/moved. */
    if(r15_have_gyro_encoder && robot_telemetry.r15.state==R15_SENSOR_READY &&
       (v53c1_snapshot.state==V53C1_RUNNING||v53c1_snapshot.state==V53C1_EXITING) &&
       gyro_age(now)>ROBOT_R15_GYRO_INTEGRATION_GAP_MS &&
       (motor_bridge_snapshot.applied_left || motor_bridge_snapshot.applied_right ||
        abs((int16_t)(uint16_t)(l-r15_gyro_l))>ROBOT_R15_STILL_TICKS ||
        abs((int16_t)(uint16_t)(r-r15_gyro_r))>ROBOT_R15_STILL_TICKS)){
      /* Real sample after a missing interval cannot recover the missing yaw.
       * Pause now; only a bounded encoder drift + full stationary recovery
       * may allow mission resume. Preserve last good encoder reference. */
      r15_begin_recovery(R15_CAUSE_GYRO_STALE,now);return;
    }
    r15_gyro_l=l;r15_gyro_r=r;r15_have_gyro_encoder=1U;
    t_gyro_sample=now;
    SensorFusion_PushGyro(gyro_z,t_gyro_sample);
    imu_count=0;
  } else {
    robot_telemetry.gyro_read_failures++;
    if(++imu_count>5) {robot_telemetry.mpu_online=0; gyro_z=0;}
    if(mission_active()&&robot_telemetry.r15.state==R15_SENSOR_READY){
      /* Only this actual read failure can select the fast NACK path. An
       * old HAL status from a different incident cannot qualify it. */
      fast_fault_hint=1U;
      r15_begin_recovery(R15_CAUSE_GYRO_STALE,HAL_GetTick());
      fast_fault_hint=0U;
    }
  }
}
static void encoder_sample(uint32_t now)
{
  uint16_t l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  uint16_t r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  /* Difference modulo 2^16 works as signed int16 if <32768 counts/step. */
  int16_t raw_l=(int16_t)(uint16_t)(l-prev_l);
  int16_t raw_r=(int16_t)(uint16_t)(r-prev_r);
  prev_l=l; prev_r=r;
  robot_telemetry.left_ticks+=(int32_t)raw_l*ROBOT_ENCODER_LEFT_POLARITY;
  robot_telemetry.right_ticks+=(int32_t)raw_r*ROBOT_ENCODER_RIGHT_POLARITY;
  const uint32_t elapsed_ms=(uint32_t)(now-t_odo);
  if(elapsed_ms<ROBOT_ODOMETRY_PERIOD_MS)return;
  raw_l=(int16_t)(uint16_t)(l-odo_prev_l);
  raw_r=(int16_t)(uint16_t)(r-odo_prev_r);
  odo_prev_l=l;odo_prev_r=r;

  Odometry_Step(raw_l,raw_r,elapsed_ms,sensors_ready(),gyro_age(now));
  robot_telemetry.x_m=odometry_pose.x_m;
  robot_telemetry.y_m=odometry_pose.y_m;
  robot_telemetry.heading_rad=odometry_pose.heading_rad;

  robot_telemetry.heading_encoder_rad=odometry_pose.heading_encoder_rad;
  robot_telemetry.heading_gyro_rad=fusion_diagnostics.heading_gyro_rad;
  robot_telemetry.heading_fused_total_rad=odometry_pose.heading_fused_total_rad;
  
  robot_telemetry.gyro_sample_count=fusion_diagnostics.gyro_sample_count;

  robot_telemetry.gyro_gap_count=fusion_diagnostics.gyro_gap_count;
  robot_telemetry.gyro_max_gap_ms=fusion_diagnostics.gyro_max_gap_ms;

  t_odo=now;
}
static void line_sample(void)
{
  robot_telemetry.line_left = HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_15)==ROBOT_IR_ACTIVE_LEVEL;
  robot_telemetry.line_right= HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_14)==ROBOT_IR_ACTIVE_LEVEL;
}
static void inputs_init(void)
{
  GPIO_InitTypeDef g={0};
  __HAL_RCC_GPIOA_CLK_ENABLE();__HAL_RCC_GPIOB_CLK_ENABLE();
  g.Pin=GPIO_PIN_14|GPIO_PIN_15;g.Mode=GPIO_MODE_INPUT;g.Pull=GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB,&g);
  /* SW1 PA3 and SW2 PA5 are configured by MX_GPIO_Init(). */
  /* MPU INT PA8 not needed in polling mode. */
}
static void r15_transition(R15SensorState state,uint32_t now)
{
  robot_telemetry.r15.state=(uint8_t)state;
  r15_state_since=now;
}
static void r15_still_reference(uint32_t now)
{
  r15_still_l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  r15_still_r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  r15_still_since=now;
}
static uint8_t r15_wheels_still(void)
{
  const uint16_t l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  const uint16_t r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  return (uint8_t)(abs((int16_t)(uint16_t)(l-r15_still_l))<=ROBOT_R15_STILL_TICKS &&
                   abs((int16_t)(uint16_t)(r-r15_still_r))<=ROBOT_R15_STILL_TICKS);
}
static void r15_invalidate_samples(void)
{
  robot_telemetry.r15.gyro_trusted=0U;
  robot_telemetry.mpu_online=0U;
  gyro_config_ok=0U;
  r15_have_gyro_encoder=0U;imu_count=0U;
  memset(tof_last_good_ms,0,sizeof(tof_last_good_ms));
  memset(r15_tof_packet_ms,0,sizeof(r15_tof_packet_ms));
  /* Keep the accumulated gyro heading and encoder pose for diagnosis.
   * Only real new samples may restore freshness. */
  SensorFusion_RebaseClock();
  SensorQuality_Reset();
  for(uint8_t i=0U;i<3U;i++){
    robot_telemetry.tof_valid[i]=0U;
    robot_telemetry.tof_online[i]=0U;

    robot_telemetry.distance_mm[i]=0U;
    robot_telemetry.tof_age_ms[i]=UINT32_MAX;
    nav_safety.last_packet_ms[i]=0U;
    nav_safety.range_state[i]=NAV_RANGE_LOST;
    R14Telemetry_RecordRange(i,253U,0U);
  }
  nav_safety.front_soft_near_streak=0U;
  nav_safety.front_release_streak=0U;
  nav_safety.decision=NAV_HOLD;
}
static uint8_t r1661_pause_mission(uint32_t now)
{
  if(recovery_active||!mission_active()||!motion_runtime.armed||
     gyro_guard.fault!=R15_GYRO_OK||!r15_have_gyro_encoder||
     !MotionRuntime_PauseSensor(&motion_runtime,now,control_heading(),
                         robot_telemetry.left_ticks,robot_telemetry.right_ticks))return 0U;
  recovery_active=1;recovery_ref_l=r15_gyro_l;recovery_ref_r=r15_gyro_r;
  recovery_clear_since=recovery_blocked_since=0;recovery_imu_since=now;robot_telemetry.mission_pauses++;
  robot_telemetry.mission_recovery_state=1;
  robot_telemetry.mission_pause_start_ms=now;robot_telemetry.mission_pause_end_ms=0;
  robot_telemetry.mission_drift_mm=robot_telemetry.mission_drift_deg=0;
  return 1U;
}
static void r15_begin_recovery(R15SensorCause cause,uint32_t now)
{
  R15SensorDiagnostics *d=&robot_telemetry.r15;
  d->cause=(uint8_t)cause;
  d->fault_time_ms=now;
  d->fault_gyro_age_ms=gyro_age(now);
  d->fault_front_mm=robot_telemetry.distance_mm[1];
  d->fault_front_valid=robot_telemetry.tof_valid[1];
  d->fault_gyro_encoder_error_deg=gyro_guard.error_deg;
  if(gyro_guard.fault!=R15_GYRO_OK)d->quality_fault=gyro_guard.fault;
  const uint8_t fast_ok=(uint8_t)(fast_fault_hint&&!recovery_active&&
       cause==R15_CAUSE_GYRO_STALE&&d->i2c_source==1U&&
       d->i2c_error==HAL_I2C_ERROR_AF&&d->i2c_lines==3U&&
       d->i2c_state==HAL_I2C_STATE_READY&&gyro_config_ok&&d->gyro_trusted&&
       gyro_age(now)<=ROBOT_MOTION_MAX_GYRO_AGE_MS);
  if(fast_recovery){d->fast_fallbacks++;fast_recovery=0U;}
  if(mission_active() && motion_runtime.armed){
    if(recovery_active){
      /* A new fault during verification/clearance must not restart the
       * bounded mission timer or displacement reference. */
      recovery_clear_since=0;
      robot_telemetry.mission_recovery_state=1;
    }else if((cause==R15_CAUSE_GYRO_STALE||cause==R15_CAUSE_MPU_OFFLINE||
              cause==R15_CAUSE_TOF_OFFLINE)&&r1661_pause_mission(now)){
      fast_recovery=fast_ok;
    }
    /* Even non-resumable faults cut motor output immediately. The original
     * runtime/route abort still records the cause later in this loop. */
    MotorControl_Stop();
  }
  r15_tof_retry=(cause==R15_CAUSE_TOF_OFFLINE);
  recovery_imu_since=now;
  r15_attempt=0U;
  R162_InvalidateRays();
  r15_invalidate_samples();
  r15_still_reference(now);
  r15_transition(R15_SENSOR_WAIT_STILL,now);
}
static void r15_failed_attempt(uint8_t result,uint32_t now)
{
  robot_telemetry.r15.last_result=result;
  robot_telemetry.r15.failures++;
  if(fast_recovery){
    fast_recovery=0U;robot_telemetry.r15.fast_fallbacks++;
    r15_invalidate_samples();r15_still_reference(now);
    /* Escalate immediately to the original full recovery, same mission
     * deadline. No repeated quick retry of a failing bus. */
    r15_transition(R15_SENSOR_WAIT_STILL,now);return;
  }
  r15_invalidate_samples();
  /* Power down all ToF addresses before retry; avoids 0x29 collisions. */
  LaserBackend_AllShutdown();
  /* Retry ToF-specific init/packet failures indefinitely at zero PWM.
   * A failed shared bus, MPU or stationary calibration keeps its original
   * bounded failure policy. ToF phase-fail packets alone never reset the bus. */
  if(result==R15_RESULT_TOF_INIT||result==R1662_RESULT_TOF_PACKETS){
    r15_tof_retry=1U;r15_attempt=0U;
  }else{
    if(r15_tof_retry)recovery_imu_since=now;
    r15_tof_retry=0U;
  }
  r15_transition(!r15_tof_retry&&r15_attempt>=ROBOT_R15_RECOVERY_ATTEMPTS?
                 R15_SENSOR_FAILED:R15_SENSOR_BACKOFF,now);
}
static uint8_t r15_recent_tof_packets(uint32_t now)
{
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
  for(uint8_t i=0U;i<3U;i++){
    if(!robot_telemetry.tof_online[i] || !r15_tof_packet_ms[i] ||
       (uint32_t)(now-r15_tof_packet_ms[i])>ROBOT_TOF_STALE_TIMEOUT_MS)return 0U;
  }
#else
  (void)now;
#endif
  return 1U;
}
static void r15_start_calibration(uint32_t now, uint8_t fast)
{
  R15Calibration_Reset(&gyro_calibration);
  robot_telemetry.r15.calibration_samples=0U;
  robot_telemetry.r15.calibration_span_raw=0U;
  robot_telemetry.r15.calibration_std_dps=0.0f;
  if(!fast)r15_still_reference(now);
  r15_cal_sample_ms=now;
  r15_transition(fast?R1661_SENSOR_FAST_SAMPLE:R15_SENSOR_CALIBRATE,now);
}
static void r15_service(uint32_t now)
{
  R15SensorDiagnostics *d=&robot_telemetry.r15;
  /* No pin remap or sensor calibration while a route can output PWM.
   * The existing runtime and route abort must finish first. */
  if(d->state==R15_SENSOR_READY || d->state==R15_SENSOR_FAILED ||
     (mission_active()&&!recovery_active) || motion_runtime.state==MOTION_RUNNING ||
     motion_runtime.state==MOTION_HOLD)return;
  if(motor_bridge_snapshot.applied_left || motor_bridge_snapshot.applied_right){
    MotorControl_Stop();r15_still_reference(now);return;
  }
  switch(d->state){
  case R15_SENSOR_WAIT_STILL:
    if(!r15_wheels_still())r15_still_reference(now);
    if((uint32_t)(now-r15_state_since)>=ROBOT_R15_STILL_TIMEOUT_MS){
      d->last_result=R15_RESULT_STILL_TIMEOUT;d->failures++;
      r15_transition(R15_SENSOR_FAILED,now);
    }else if((uint32_t)(now-r15_still_since)>=ROBOT_R15_STILL_MS){
      MotorControl_Stop();
      r15_transition(fast_recovery?R1661_SENSOR_FAST_CHECK:R15_SENSOR_BUS_CLEAR,now);
    }
    break;
  case R1661_SENSOR_FAST_CHECK:
    if(!r15_wheels_still()){
      r15_failed_attempt(R15_RESULT_CAL_MOVED,now);break;
    }
    d->fast_attempts++;d->attempts++;
    if(R15I2c_LineLevels()!=3U||!imu_verify_existing_config()||
       R15I2c_LineLevels()!=3U){
      r15_failed_attempt(R15_RESULT_MPU_CONFIG,HAL_GetTick());break;
    }
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
    for(uint8_t k=0;k<3;k++){
      if(!LaserBackend_IsReady(k)){r15_failed_attempt(R15_RESULT_TOF_INIT,HAL_GetTick());return;}
      robot_telemetry.tof_online[k]=1U;
    }
#endif
    r15_start_calibration(HAL_GetTick(),1U);
    break;
  case R15_SENSOR_BUS_CLEAR: {
    if(!r15_wheels_still()){
      r15_still_reference(now);r15_transition(R15_SENSOR_WAIT_STILL,now);break;
    }
    r15_attempt++;d->attempts++;
    LaserBackend_AllShutdown();
    HAL_Delay(20U);
    const R15BusResult result=R15I2c_Clear();
    d->bus_lines_after=R15I2c_LineLevels();
    if(result!=R15_BUS_OK){
      r15_i2c_failure(6U);
      r15_failed_attempt((uint8_t)result,HAL_GetTick());break;
    }
    VL53L0X_STM32_BindI2C(&hi2c1);
    r15_transition(R15_SENSOR_MPU_CONFIG,HAL_GetTick());
    break;
  }
  case R15_SENSOR_MPU_CONFIG:
    if(!imu_configure()){
      r15_failed_attempt(R15_RESULT_MPU_CONFIG,HAL_GetTick());break;
    }
    r15_tof_slot=0U;
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
    r15_transition(R15_SENSOR_TOF_INIT,HAL_GetTick());
#else
    r15_start_calibration(HAL_GetTick(),0U);
#endif
    break;
  case R15_SENSOR_TOF_INIT:
    if(LaserBackend_Init(r15_tof_slot,&hi2c1,r15_addresses[r15_tof_slot])!=HAL_OK){
      r15_i2c_failure((uint8_t)(3U+r15_tof_slot));
      r15_failed_attempt(R15_RESULT_TOF_INIT,HAL_GetTick());break;
    }
    robot_telemetry.tof_online[r15_tof_slot]=1U;
    if(++r15_tof_slot>=3U)r15_start_calibration(HAL_GetTick(),0U);
    break;
  case R1661_SENSOR_FAST_SAMPLE:
  case R15_SENSOR_CALIBRATE: {
    const uint8_t fast=(uint8_t)(d->state==R1661_SENSOR_FAST_SAMPLE);
    if(!r15_wheels_still()){
      r15_failed_attempt(fast?R15_RESULT_CAL_QUALITY:R15_RESULT_CAL_MOVED,now);break;
    }
    if(now-r15_state_since>=(fast?ROBOT_R1661_FAST_SAMPLE_TIMEOUT_MS:ROBOT_R15_CAL_TIMEOUT_MS)){
      r15_failed_attempt(R15_RESULT_CAL_QUALITY,now);break;
    }
    if(now-r15_cal_sample_ms<10U)break;
    r15_cal_sample_ms=now;
    uint8_t data[2];
    if(!imu_read(0x47,data,2)){
      robot_telemetry.gyro_read_failures++;
      r15_failed_attempt(R15_RESULT_CAL_IO,HAL_GetTick());break;
    }
    const int16_t raw=(int16_t)((uint16_t)data[0]<<8|data[1]);
    robot_telemetry.gyro_raw_z=raw;
    R15Calibration_Add(&gyro_calibration,raw);
    d->calibration_samples=gyro_calibration.count;
    d->calibration_span_raw=(uint16_t)((int32_t)gyro_calibration.max-gyro_calibration.min);
    d->calibration_std_dps=R15Calibration_StdDps(&gyro_calibration);
    if(gyro_calibration.count<(fast?ROBOT_R1661_FAST_SAMPLES:ROBOT_R15_CAL_SAMPLES))break;
    if(fast){
      /* Verify the existing bias; never learn a new bias from short window. */
      if(gyro_calibration.max<=gyro_calibration.min||
         fabsf(gyro_calibration.mean-(float)gyro_offset_raw)>131.0f*ROBOT_R1661_FAST_BIAS_CHANGE_DPS||
         d->calibration_std_dps>ROBOT_R15_CAL_MAX_STD_DPS||
         (float)d->calibration_span_raw>131.0f*ROBOT_R15_CAL_MAX_SPAN_DPS){
        r15_failed_attempt(R15_RESULT_CAL_QUALITY,HAL_GetTick());break;
      }
    }else{
      if(!R15Calibration_Valid(&gyro_calibration)){
        r15_failed_attempt(R15_RESULT_CAL_QUALITY,HAL_GetTick());break;
      }
      gyro_offset_raw=RobotMath_RoundI16(gyro_calibration.mean);
      robot_telemetry.gyro_bias_raw=gyro_offset_raw;
    }
    R15GyroGuard_Reset(&gyro_guard);SensorFusion_RebaseClock();
    robot_telemetry.mpu_online=1U;imu_count=0U;r15_have_gyro_encoder=0U;
    r15_verify_base_count=fusion_diagnostics.gyro_sample_count;
    r15_verify_good=0U;
    r15_transition(R15_SENSOR_VERIFY,HAL_GetTick());
    break;
  }
  case R15_SENSOR_VERIFY:
    if(fast_recovery&&(imu_count||!robot_telemetry.mpu_online)){
      r15_failed_attempt(R15_RESULT_VERIFY,now);break;
    }
    if(gyro_guard.fault!=R15_GYRO_OK){
      d->quality_fault=gyro_guard.fault;
      r15_failed_attempt(R15_RESULT_VERIFY,now);break;
    }
    if(!r15_wheels_still()){
      r15_failed_attempt(R15_RESULT_CAL_MOVED,now);break;
    }
    if((uint32_t)(now-r15_state_since)>=ROBOT_R15_VERIFY_TIMEOUT_MS){
      r15_failed_attempt((robot_telemetry.mpu_online&&imu_count==0U&&
         gyro_age(now)<=ROBOT_GYRO_MAX_AGE_MS&&
         fusion_diagnostics.gyro_sample_count-r15_verify_base_count>=5U&&
         !r15_recent_tof_packets(now))?R1662_RESULT_TOF_PACKETS:R15_RESULT_VERIFY,now);break;
    }
    if(robot_telemetry.mpu_online && imu_count==0U &&
       gyro_age(now)<=ROBOT_GYRO_MAX_AGE_MS &&
       fusion_diagnostics.gyro_sample_count-r15_verify_base_count>=5U &&
       r15_recent_tof_packets(now)){
      if(!r15_verify_good){r15_verify_good=1U;r15_verify_since=now;}
      else if((uint32_t)(now-r15_verify_since)>=ROBOT_R15_VERIFY_MS){
        d->gyro_trusted=1U;d->successes++;d->last_result=0U;d->quality_fault=0U;
        if(fast_recovery){d->fast_successes++;fast_recovery=0U;}
        R15GyroGuard_Reset(&gyro_guard);
        r15_tof_retry=0U;r15_transition(R15_SENSOR_READY,now);
      }
    }else r15_verify_good=0U;
    break;
  case R15_SENSOR_BACKOFF:
    if((uint32_t)(now-r15_state_since)>=ROBOT_R15_RECOVERY_BACKOFF_MS){
      r15_still_reference(now);r15_transition(R15_SENSOR_WAIT_STILL,now);
    }
    break;
  default:break;
  }
}

static void r15_check_health(uint32_t now)
{
  if(!sampling_allowed())return;
  const uint32_t age=gyro_age(now);
  if(robot_telemetry.mpu_online && age<=ROBOT_MOTION_MAX_GYRO_AGE_MS &&
     (uint32_t)(now-r15_guard_ms)>=ROBOT_ODOMETRY_PERIOD_MS){
    r15_guard_ms=now;
    const float dl=6.28318530718f*ROBOT_WHEEL_RADIUS_M*
        (float)robot_telemetry.left_ticks/ROBOT_ENCODER_LEFT_CPR;
    const float dr=6.28318530718f*ROBOT_WHEEL_RADIUS_M*
        (float)robot_telemetry.right_ticks/ROBOT_ENCODER_RIGHT_CPR;
    R15GyroGuard_Update(&gyro_guard,now,
        (uint8_t)(mission_active()&&!recovery_active),motion_runtime.since_ms,
        fusion_diagnostics.heading_gyro_rad*R15_RAD_TO_DEG,
        (dr-dl)*R15_RAD_TO_DEG/ROBOT_WHEEL_BASE_M);
    robot_telemetry.r15.gyro_encoder_error_deg=gyro_guard.error_deg;
  }
  if(robot_telemetry.r15.state!=R15_SENSOR_READY)return;
  if(!robot_telemetry.mpu_online)r15_begin_recovery(R15_CAUSE_MPU_OFFLINE,now);
  else if(age>ROBOT_MOTION_MAX_GYRO_AGE_MS)r15_begin_recovery(R15_CAUSE_GYRO_STALE,now);
  else if(gyro_guard.fault!=R15_GYRO_OK)r15_begin_recovery(R15_CAUSE_GYRO_QUALITY,now);
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
  else if(!r15_recent_tof_packets(now))r15_begin_recovery(R15_CAUSE_TOF_OFFLINE,now);
#endif
}
void RobotApp_Init(void)
{
 status_led_init();
 memset(&robot_telemetry,0,sizeof(robot_telemetry));
 memset(tof_last_good_ms,0,sizeof(tof_last_good_ms));
 tof_turn=imu_count=gyro_config_ok=0U;
 gyro_z=0.0f;gyro_offset_raw=0;
 SensorQuality_Reset();
 NavigationSafety_Init(&nav_safety,HAL_GetTick());
 inputs_init();
 MotorControl_Init();
 MotionRuntime_Init(&motion_runtime);
 D1Start_Init();
 (void)HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
 (void)HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
 odo_prev_l=prev_l=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
 odo_prev_r=prev_r=(uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
 VL53L0X_STM32_BindI2C(&hi2c1);
 LaserBackend_AllShutdown();
 uint32_t now=HAL_GetTick();
 t_odo=t_imu=t_tof=last_loop_ms=last_motion_update_ms=now;
 t_gyro_sample=0U;
 Odometry_Reset(0.0f,0.0f,0.0f);
 line_sample();
 robot_telemetry.fault=(uint8_t)(!robot_telemetry.tof_online[1] && ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U);
 robot_telemetry.nav_state=nav_safety.decision;
 for(uint8_t i=0;i<3U;i++)robot_telemetry.nav_range_state[i]=nav_safety.range_state[i];
#if ROBOT_V53C_FIXED_PREVIEW_ENABLE == 1U
 V53C_FixedRoutePreview_Build(); /* build static route; no motor command */
#if ROBOT_V53C1_PREVIEW_ENABLE == 1U
#if ROBOT_CONTINUOUS_COURSE
 Continuous_Preview();
#else
 V53C1_PreviewBuild(); /* signed turns and distance preview, NO PWM */
#endif
#endif
#endif
 R162_Init();
 R14Telemetry_Init(HAL_GetTick());
 R15GyroGuard_Reset(&gyro_guard);
 r15_begin_recovery(R15_CAUSE_BOOT,HAL_GetTick());
}
/* The compiled production baseline remains motor-disabled. V5.3 must validate
 * the swept footprint, arena route, pose confidence and motion owner first. */
/* Diagnostic codes persist in robot_telemetry after ABORT:
 * 1 SW2, 2 NAV_HOLD, 3 front ToF invalid, 4 IMU offline,
 * 5 gyro stale, 6 loop too old (blocking work), 7 runtime not armed/ready,
 * 8 argument or heading invalid, 9 runtime Begin rejected,
 * 10 R15 sensor supervisor not ready.
 * Nothing here bypasses a safety gate, changes PI, or outputs PWM. */
static void request_rejected(uint8_t code){
  robot_telemetry.motion_request_last_reject=code;
  robot_telemetry.motion_request_reject_count++;

}
static R162Input r164_input(uint32_t now){
 R162Input dyn={0};
 dyn.now=now;dyn.gyro_age=gyro_age(now);
 const float h0=(float)ROBOT_V53D1_START_HEADING_DEG*0.01745329252f;
 dyn.x=ROBOT_V53D1_START_X_MM+1000.0f*(cosf(h0)*robot_telemetry.x_m-sinf(h0)*robot_telemetry.y_m);
 dyn.y=ROBOT_V53D1_START_Y_MM+1000.0f*(sinf(h0)*robot_telemetry.x_m+cosf(h0)*robot_telemetry.y_m);
 dyn.heading_deg=ROBOT_V53D1_START_HEADING_DEG+robot_telemetry.heading_rad*57.295779513f;
 dyn.gyro_rad=control_heading();
 dyn.gyro_world_deg=ROBOT_V53D1_START_HEADING_DEG+dyn.gyro_rad*57.295779513f;
 dyn.gyro_consistency_deg=(dyn.gyro_rad-fusion_diagnostics.heading_gyro_rad-control_raw_offset)*R15_RAD_TO_DEG;
 dyn.left=robot_telemetry.left_ticks;dyn.right=robot_telemetry.right_ticks;
 dyn.sw2=(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5)==GPIO_PIN_RESET);dyn.ir=(nav_safety.ir_confirmed[0]||nav_safety.ir_confirmed[1]||robot_telemetry.line_left||robot_telemetry.line_right);
 dyn.gyro_ok=sensors_ready();dyn.nav=nav_safety.decision;
 for(uint8_t k=0;k<3;k++){
   dyn.stamp[k]=tof_last_good_ms[k];dyn.mm[k]=robot_telemetry.distance_mm[k];
   dyn.valid[k]=robot_telemetry.tof_online[k]&&robot_telemetry.tof_valid[k]&&
     r15_tof_packet_ms[k]==tof_last_good_ms[k];
 }
 return dyn;
}
static uint8_t motion_request_guard(uint8_t is_turn,float target,uint32_t now){
  if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5)==GPIO_PIN_RESET)return 1U;
  if(!sensors_ready()||recovery_active)return 10U;
  if(ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U && nav_safety.decision==NAV_HOLD){
#if ROBOT_CONTINUOUS_COURSE
   return 2U; /* HOLD here represents the boundary or loss of ranging packets. */
#else
   R162Input raw=r164_input(now);
   if(!is_turn||!r162_snapshot.pivot_permit||!R162_CanPivotWhileHeld(&raw))return 2U;
#endif
  }
  if(!r15_recent_tof_packets(now))return 3U;
  if(!robot_telemetry.mpu_online)return 4U;
  if(gyro_age(now)>ROBOT_MOTION_MAX_GYRO_AGE_MS)return 5U;
  /* A long blocking loop must not launch a new motion on an old command. */
  if((uint32_t)(now-last_loop_ms)>ROBOT_MOTION_MAX_LOOP_GAP_MS)return 6U;
  if(!motion_runtime.armed ||
     (motion_runtime.state!=MOTION_READY && motion_runtime.state!=MOTION_DONE))return 7U;
  if(!isfinite(control_heading())||!isfinite(target))return 8U;
  if(is_turn && (fabsf(target)<ROBOT_MOTION_TURN_MIN_DEG ||
                 fabsf(target)>ROBOT_MOTION_TURN_MAX_DEG))return 8U;
  if(!is_turn && (target<=0.0f || target>ROBOT_MOTION_FORWARD_MAX_MM))return 8U;
  return 0U;
}
/* D1-R7: Dispatch may do substantial route validation AFTER the precontrol
 * gyro refresh. The request guard must therefore inspect a sample refreshed
 * at the actual command boundary. Do not loosen the gyro age threshold.
 * On failed I2C read the existing freshness guard rejects the command.
 * PWM remains zero until MotionRuntime_BeginTurn/Forward accepts it. */
static __attribute__((noinline)) void d1_refresh_gyro(uint32_t now,uint8_t allowed)
{
  if(allowed&&robot_telemetry.mpu_online&&
     gyro_age(now)>=ROBOT_D1_GYRO_REFRESH_TRIGGER_MS){
    imu_sample();t_imu=HAL_GetTick();
  }
  robot_telemetry.heading_gyro_rad=fusion_diagnostics.heading_gyro_rad;
}
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
static __attribute__((noinline)) uint8_t request_motion(uint8_t turn,float value,float heading)
{
  d1_refresh_gyro(HAL_GetTick(),1U);
  uint32_t now=HAL_GetTick();
  uint8_t reject=motion_request_guard(turn,value,now);
  if(reject){
    request_rejected(reject);
    if(reject==1U)MotionRuntime_Emergency(&motion_runtime,now);
    return 0U;
  }
  encoder_sample(now);
  uint8_t ok=turn?
    MotionRuntime_BeginTurn(&motion_runtime,value,now,control_heading(),
                           robot_telemetry.left_ticks,robot_telemetry.right_ticks):
    MotionRuntime_BeginForward(&motion_runtime,value,now,control_heading(),heading,
                              robot_telemetry.left_ticks,robot_telemetry.right_ticks);
  if(!ok)request_rejected(9U);
  return ok;
}
#endif
uint8_t RobotApp_RequestTurnDeg(float signed_degrees)
{
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
 return request_motion(1U,signed_degrees,0.0f);
#else
 (void)signed_degrees;return 0U;
#endif
}
uint8_t RobotApp_RequestForwardMm(float positive_mm,float target_heading_rad)
{
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
 return request_motion(0U,positive_mm,target_heading_rad);
#else
 (void)positive_mm;(void)target_heading_rad;return 0U;
#endif
}
/* D1-R3 timing recovery.  A new motion command must use a FRESH gyro
 * sample measured after all foreground work (including the ToF poll),
 * not one sampled before a possibly long I2C/processing interval.
 * Never synthesize a gyro sample, enlarge the 55 ms freshness limit, or
 * command PWM if an I2C refresh fails.  MotionRuntime owns all motors. */
static void d1_refresh_gyro_before_control(void)
{
  d1_refresh_gyro(HAL_GetTick(),sampling_allowed());
}
/* Mission recovery is a separate supervisor from obstacle HOLD. Do not run
 * any planner/route owner while the command is suspended; keep true wall time.
 * No attempt to drive with encoder-only heading. */
static uint8_t r166_mission_step(uint32_t now,uint8_t sw2,uint8_t ir,uint32_t control_gap)
{
 if(!recovery_active)return 0U;
 const uint32_t elapsed=now-robot_telemetry.mission_pause_start_ms;
 MotorControl_Stop();
 const float dl=(float)(int16_t)(uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim3)-recovery_ref_l)*
    ROBOT_ENCODER_LEFT_POLARITY*(6283.18530718f*ROBOT_WHEEL_RADIUS_M/ROBOT_ENCODER_LEFT_CPR);
 const float dr=(float)(int16_t)(uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim2)-recovery_ref_r)*
    ROBOT_ENCODER_RIGHT_POLARITY*(6283.18530718f*ROBOT_WHEEL_RADIUS_M/ROBOT_ENCODER_RIGHT_CPR);
 const float drift=fmaxf(fabsf(dl),fabsf(dr));
 const float yaw=fabsf((dr-dl)*R15_RAD_TO_DEG/(1000.0f*ROBOT_WHEEL_BASE_M));
 robot_telemetry.mission_drift_mm=fmaxf(robot_telemetry.mission_drift_mm,drift);
 robot_telemetry.mission_drift_deg=fmaxf(robot_telemetry.mission_drift_deg,yaw);
 v53c1_snapshot.run_elapsed_ms=now-v53c1_snapshot.run_start_ms;
 MotionReason failure=MOTION_OK;
 if(sw2)failure=MOTION_SW2;
 else if(ir)failure=MOTION_IR;
 else if((!sensors_ready()&&!r15_tof_retry&&now-recovery_imu_since>=ROBOT_R166_PAUSE_TIMEOUT_MS)||
         !motion_runtime.armed||
         motion_runtime.state!=MOTION_RECOVERY||
         robot_telemetry.r15.state==R15_SENSOR_FAILED||gyro_guard.fault!=R15_GYRO_OK||
         robot_telemetry.mission_drift_mm>ROBOT_R166_MAX_WHEEL_DRIFT_MM||
         robot_telemetry.mission_drift_deg>ROBOT_R166_MAX_YAW_DRIFT_DEG||
         Arena_GetRevision()!=v53c1_snapshot.map_revision||
         !isfinite(control_heading()))failure=MOTION_RECOVERY_FAILED;
 if(failure!=MOTION_OK){
   MotionRuntime_SensorFault(&motion_runtime,failure,now,control_heading(),
                                  robot_telemetry.left_ticks,robot_telemetry.right_ticks);
   V53C1_RecoveryAbort(now,&motion_runtime,failure==MOTION_SW2?V53C1_SW2:V53C1_SENSOR);
   robot_telemetry.mission_recovery_state=4;
 }else{
   /* Keep encoder progress current during coasting, no PWM. */
   MotionRuntime_Update(&motion_runtime,now,0,0,0,NAV_HOLD,0,0,UINT32_MAX,
         control_heading(),robot_telemetry.left_ticks,robot_telemetry.right_ticks,control_gap);
   if(sensors_ready()){
     robot_telemetry.mission_recovery_state=2;
     uint8_t clear=(uint8_t)(gyro_age(now)<=ROBOT_GYRO_MAX_AGE_MS&&
           control_gap<=ROBOT_MOTION_MAX_LOOP_GAP_MS&&
           r15_wheels_still()&&now-r15_still_since>=ROBOT_R15_STILL_MS);
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
     R162Input raw_observe=r164_input(now);
#if ROBOT_CONTINUOUS_COURSE
     uint8_t rays_ready=r15_recent_tof_packets(now);
#else
     uint8_t rays_ready=1U;
     for(uint8_t k=0;k<3U;k++){
       if(!raw_observe.valid[k]||!raw_observe.stamp[k]||
          now-raw_observe.stamp[k]>ROBOT_R162_FRESH_MS||
          now-raw_observe.stamp[k]>elapsed||sensor_quality[k].valid_samples<2U)rays_ready=0;
     }
#endif
     clear&=rays_ready;
     R162_RecoveryObserve(&raw_observe);
     if(clear){
       R162Input raw=raw_observe;
       if(R162_RecoveryTryReplan(&raw,&motion_runtime)){
         /* New dynamic phase already has the current clock. Do not shift
          * that freshly created timer by the old paused duration. */
         V53C1_RecoveryAdvanceClocks(elapsed);
         R164_RecoveryAdvanceClocks(elapsed);
         robot_telemetry.mission_recovery_state=5;
         robot_telemetry.mission_resumes++;
         control_raw_offset=control_heading()-fusion_diagnostics.heading_gyro_rad;
         R15GyroGuard_Reset(&gyro_guard);
         goto recovery_finished;
       }
     }
#if !ROBOT_CONTINUOUS_COURSE
     if(raw_observe.mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM)clear=0;
     for(uint8_t k=0;k<3U;k+=2U){
       if(raw_observe.mm[k]<=ROBOT_V51_FRONT_HARD_STOP_MM)clear=0;
     }
#endif
#endif
     if(nav_safety.decision==NAV_HOLD||(!ROBOT_CONTINUOUS_COURSE&&nav_safety.decision!=NAV_GO))clear=0;
#if ROBOT_CONTINUOUS_COURSE
     if(clear&&!r162_snapshot.owns&&v53c1_snapshot.state==V53C1_RUNNING){
       R162Input raw=r164_input(now);
       float x=raw.x,y=raw.y;
       if(motion_runtime.path_active)clear=Continuous_Ahead(&raw,ROBOT_COURSE_LOOKAHEAD_MM,&x,&y);
       if(clear)clear=Continuous_CorridorClear(&raw,x,y);
     }
#else
     if(clear&&!r162_snapshot.owns&&v53c1_snapshot.state==V53C1_RUNNING&&v53c1_snapshot.phase<7U){
       R162Input raw=r164_input(now),world;
       float scale=1.0f,offset=0.0f;
       if(r162_snapshot.calibrated&&R162_TransformAnchored(&raw,&world)){
         offset=(world.gyro_world_deg-raw.gyro_world_deg)*0.01745329252f;
         scale=r162_snapshot.scale;raw=world;
       }
       if(!Arena_WorldSegmentClear(raw.x,raw.y,raw.x,raw.y))clear=0;
       else if(motion_runtime.kind==MOTION_FORWARD&&
               (motion_runtime.sensor_previous_state==MOTION_RUNNING||motion_runtime.sensor_previous_state==MOTION_HOLD)){
         float h=(motion_runtime.forward_heading+ROBOT_V53D1_START_HEADING_DEG*0.01745329252f+offset);
         float remaining=fmaxf(0,motion_runtime.target_mm-motion_runtime.travel_mm)*scale;
         if(!Arena_WorldSegmentClear(raw.x,raw.y,raw.x+remaining*cosf(h),raw.y+remaining*sinf(h)))clear=0;
       }
     }
#endif
     if(clear&&(r162_snapshot.owns||v53c1_snapshot.state==V53C1_EXITING)){
       R162Input raw=r164_input(now),world;
       if(!R162_TransformAnchored(&raw,&world)||(!ROBOT_CONTINUOUS_COURSE&&!R165_SidesClear(&world)))clear=0;
       else if(v53c1_snapshot.state==V53C1_EXITING){
         if(!R162_ExitClear(world.x,world.y))clear=0;
       }else if(!R162_RecoveryMotionClear(&world,&motion_runtime))clear=0;
     }
     /* A sensor-only wait has no wall-time limit. A verified blocked
      * corridor must not turn into an indefinitely retried unsafe motion. */
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
     if(rays_ready&&!clear){
       if(!recovery_blocked_since)recovery_blocked_since=now;
       else if(now-recovery_blocked_since>=ROBOT_R166_PAUSE_TIMEOUT_MS){
         MotionRuntime_SensorFault(&motion_runtime,MOTION_RECOVERY_FAILED,now,
            control_heading(),robot_telemetry.left_ticks,robot_telemetry.right_ticks);
         V53C1_RecoveryAbort(now,&motion_runtime,V53C1_SENSOR);
         robot_telemetry.mission_recovery_state=4;
         goto recovery_finished;
       }
     }else recovery_blocked_since=0;
#endif
     if(!clear)recovery_clear_since=0;
     else if(!recovery_clear_since)recovery_clear_since=now;
     else if(now-recovery_clear_since>=ROBOT_R166_RESUME_CLEAR_MS){
       if(!MotionRuntime_ResumeSensor(&motion_runtime,now,control_heading(),
                                      robot_telemetry.left_ticks,robot_telemetry.right_ticks))return 1U;
       V53C1_RecoveryAdvanceClocks(elapsed);
       R162_RecoveryAdvanceClocks(elapsed);
       R164_RecoveryAdvanceClocks(elapsed);
       robot_telemetry.mission_recovery_state=3;robot_telemetry.mission_resumes++;
       /* New gyro sample is real; rebase only the independent comparison
        * reference after the bounded coast, never rewrite sensor history. */
       control_raw_offset=control_heading()-fusion_diagnostics.heading_gyro_rad;
       R15GyroGuard_Reset(&gyro_guard);
     }
   }else{recovery_clear_since=recovery_blocked_since=0;robot_telemetry.mission_recovery_state=1;}
   if(robot_telemetry.mission_recovery_state!=3)return 1U;
 }
recovery_finished:
 robot_telemetry.mission_pause_end_ms=now;
 robot_telemetry.mission_pause_total_ms+=elapsed;
 recovery_active=0;
 return 1U; /* next loop re-enters the original motion/route safety gates */
}
/* Fresh side rays can only reduce fixed-route forward speed; no map
 * projection or steering permission before mounting calibration. */
static float r167_side_speed_cap(uint8_t nav,uint32_t now)
{
 const float cap=motion_runtime.speed_cap_rpm;
 if(!r162_snapshot.owns&&v53c1_snapshot.state==V53C1_RUNNING&&
    v53c1_snapshot.current_segment>=3U&&
    motion_runtime.kind==MOTION_FORWARD&&
    nav==NAV_GO&&(!cap||cap>ROBOT_R167_SIDE_CAUTION_RPM)){
   for(uint8_t k=0;k<3U;k+=2U){
     if(tof_last_good_ms[k]&&
        (!ROBOT_CONTINUOUS_COURSE||now-tof_last_good_ms[k]<=ROBOT_R162_FRESH_MS)&&
        robot_telemetry.distance_mm[k]<=ROBOT_R167_SIDE_NEAR_MM)
       return ROBOT_R167_SIDE_CAUTION_RPM;
   }
 }
 return cap;
}
void RobotApp_Loop(void)
{
 uint32_t now=HAL_GetTick();
 last_loop_ms=now;
 /* Gyro and line sampling remain independent of the encoder counters. */
 if(sampling_allowed() && (uint32_t)(now-t_imu)>=10U){
   t_imu=now;if(robot_telemetry.mpu_online)imu_sample();
 }
 now=HAL_GetTick();
 line_sample();
 NavigationSafety_IR(&nav_safety,robot_telemetry.line_left,robot_telemetry.line_right,now);
 if(nav_safety.ir_confirmed[0]||nav_safety.ir_confirmed[1])robot_telemetry.fault|=0x02U;
 else robot_telemetry.fault&=(uint8_t)~0x02U;
  /* Poll ONE continuous ranging unit per step; HAL_BUSY is expected.
   * We do not wait for the ranging integration period inside the loop. */
  now=HAL_GetTick();
#if ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U
  if(sampling_allowed() && (uint32_t)(now-t_tof)>=ROBOT_TOF_POLL_PERIOD_MS) {
    t_tof=now;
    uint8_t i=tof_turn;tof_turn=(uint8_t)((tof_turn+1U)%3U);
    robot_telemetry.tof_online[i]=LaserBackend_IsReady(i);
    if(robot_telemetry.tof_online[i]) {
      uint16_t mm=0;uint8_t status=255;
      uint32_t tof_start=HAL_GetTick();
      HAL_StatusTypeDef tof_result=LaserBackend_Read(i,&mm,&status);
      const uint32_t tof_block_ms=(uint32_t)(HAL_GetTick()-tof_start);
      if(tof_block_ms>robot_telemetry.tof_max_block_ms)
        robot_telemetry.tof_max_block_ms=tof_block_ms;
      if(tof_result==HAL_OK) {
        r15_tof_packet_ms[i]=HAL_GetTick();
        R14Telemetry_RecordRange(i,status,mm);
        if(status==0U && mm>0U && mm<=ROBOT_TOF_MAX_VALID_MM) {
          static const uint8_t bias_mm[3]={ROBOT_TOF_LEFT_BIAS_MM,ROBOT_TOF_FRONT_BIAS_MM,
                                           ROBOT_TOF_RIGHT_BIAS_MM};
          /* Preserve a valid near return if the correction reaches zero. */
          mm=mm>bias_mm[i]?(uint16_t)(mm-bias_mm[i]):1U;
          robot_telemetry.distance_mm[i]=mm;
          robot_telemetry.tof_valid[i]=1U;
          tof_last_good_ms[i]=r15_tof_packet_ms[i];
          SensorQuality_OnValid(i,mm,tof_last_good_ms[i]);

        } else {
          /* One rejected packet is not a sensor outage.  Keep the previous
           * good measurement usable for at most STALE_TIMEOUT_MS.  The
           * rejection remains visible in SensorQuality telemetry. */
          SensorQuality_OnReject(i);
        }
        NavigationSafety_ToF(&nav_safety,i,1U,1U,status,mm,r15_tof_packet_ms[i]);
      } else if(tof_result==HAL_ERROR) {
        r15_i2c_failure((uint8_t)(3U+i));
        R14Telemetry_RecordRange(i,254U,0U);
        NavigationSafety_ToF(&nav_safety,i,LaserBackend_IsReady(i),0U,255U,0U,HAL_GetTick());
        SensorQuality_OnReject(i);
        robot_telemetry.tof_online[i]=LaserBackend_IsReady(i);
      }
      /* HAL_BUSY: retain last data but invalidate when too old. */
    } else {
      R14Telemetry_RecordRange(i,253U,0U);
      /* Not online: no NEW data, but do not invalidate the last good ray
       * until its bounded freshness window has expired. */
      NavigationSafety_ToF(&nav_safety,i,0U,0U,255U,0U,HAL_GetTick());
    }
  }
  now=HAL_GetTick();
  for(uint8_t i=0;i<3U;i++) {
    /* The flag means a usable recent GOOD ray, not the result of the very
     * last poll.  Never reuse one beyond the strict stale timeout. */
    robot_telemetry.tof_valid[i]=(uint8_t)(tof_last_good_ms[i]!=0U &&
        (uint32_t)(now-tof_last_good_ms[i])<=ROBOT_TOF_STALE_TIMEOUT_MS);
  }
#endif /* hardware ToF polling and freshness flags */
  SensorQuality_UpdateFreshness(now,ROBOT_TOF_STALE_TIMEOUT_MS);
  for(uint8_t i=0;i<3U;i++) {

    robot_telemetry.tof_reject_count[i]=sensor_quality[i].rejected_samples;
    robot_telemetry.tof_age_ms[i]=(sensor_quality[i].valid_samples>0U)
        ?(uint32_t)(now-sensor_quality[i].last_valid_ms):UINT32_MAX;
  }
  NavigationSafety_Evaluate(&nav_safety,now);

 robot_telemetry.nav_state=nav_safety.decision;
 for(uint8_t i=0;i<3;i++)robot_telemetry.nav_range_state[i]=nav_safety.range_state[i];
 for(uint8_t i=0;i<2;i++)robot_telemetry.nav_ir_confirmed[i]=nav_safety.ir_confirmed[i];

 if(nav_safety.range_state[1]==NAV_RANGE_NEAR||nav_safety.range_state[1]==NAV_RANGE_LOST)
    robot_telemetry.fault|=0x04U;
 else robot_telemetry.fault&=(uint8_t)~0x04U;
 /* D1-R3: ToF max-block measures only ONE poll.  Foreground time can
  * still exceed gyro freshness (observed pre-dispatch: 116 ms; gyro gap:
  * 225 ms).  Refresh immediately before motion control and use a NEW
  * HAL tick for both the sensor guard and runtime PI/watchdog timing. */
 d1_refresh_gyro_before_control();
 now=HAL_GetTick();

 /* Time spent refreshing gyro must not make the previous front range
  * appear fresher than it really is.  Keep the original 220 ms limit. */
 for(uint8_t i=0U;i<3U;i++)
   robot_telemetry.tof_valid[i]=(uint8_t)(tof_last_good_ms[i]!=0U &&
       (uint32_t)(now-tof_last_good_ms[i])<=ROBOT_TOF_STALE_TIMEOUT_MS);
 SensorQuality_UpdateFreshness(now,ROBOT_TOF_STALE_TIMEOUT_MS);
 encoder_sample(now);
 R162Input gate_input=r164_input(now);
 const uint8_t permitted_line=R164_LinePermitted(&gate_input,&motion_runtime)
#if ROBOT_CONTINUOUS_COURSE
       ||Continuous_LinePermitted(&gate_input,&motion_runtime)
#endif
       ;
 NavigationSafety_EvaluateLine(&nav_safety,now,permitted_line);
 robot_telemetry.nav_state=nav_safety.decision;
 /* Check independent yaw estimates before either accepting START or
  * authorizing this loop's motion update. */
 encoder_sample(now);
 r15_check_health(now);
 const uint8_t sw1=(uint8_t)(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_3)==GPIO_PIN_RESET);
 const uint8_t sw2=(uint8_t)(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_5)==GPIO_PIN_RESET);
 /* Boundary IR is sampled every loop and debounced by NavigationSafety.
  * A sub-55ms isolated spike must not cost the entire competition run.
  * SW2 is independent and remains immediate. */
 const uint8_t ir=(uint8_t)(!permitted_line&&(nav_safety.ir_confirmed[0]||nav_safety.ir_confirmed[1]));
 robot_telemetry.sw1_pressed=sw1;
 robot_telemetry.sw2_pressed=sw2;
 /* The latch waits for preflight, then blinks for a second before arming.
  * This live mask also cancels an acknowledged countdown on any veto. */
 uint16_t start_block=0U;
#if ROBOT_MOTION_OUTPUT_ENABLE != 1U || ROBOT_V53C1_EXECUTE_ENABLE != 1U || ROBOT_V53C1_START_ALIGNMENT_CONFIRMED != 1U
 start_block|=D1_START_BLOCK_CONFIG;
#endif
 if(v53c1_snapshot.state!=V53C1_READY || !v53c1_snapshot.route_valid)
   start_block|=D1_START_BLOCK_ROUTE;
 if(sw2)start_block|=D1_START_BLOCK_SW2;
 /* R6: transient raw IR edge is NOT an irreversible START veto.
  * Confirmed IR (debounced) remains a hard stop below. */
 if(ir)start_block|=D1_START_BLOCK_IR;
 if(!ROBOT_CONTINUOUS_COURSE&&ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U&&nav_safety.range_state[1]==NAV_RANGE_NEAR)
   start_block|=D1_START_BLOCK_FRONT_NEAR;
 if(ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U && nav_safety.decision==NAV_HOLD)start_block|=D1_START_BLOCK_NAV;
 if(!robot_telemetry.mpu_online)start_block|=D1_START_BLOCK_MPU;
 if(!sensors_ready())start_block|=D1_START_BLOCK_SENSOR_READY;
 if(!r15_recent_tof_packets(now))start_block|=D1_START_BLOCK_TOF;
 if(gyro_age(now)>ROBOT_MOTION_MAX_GYRO_AGE_MS)
   start_block|=D1_START_BLOCK_GYRO;
 if(motion_runtime.state!=MOTION_IDLE && motion_runtime.state!=MOTION_READY)
   start_block|=D1_START_BLOCK_MOTION;
 if(!isfinite(control_heading()))
   start_block|=D1_START_BLOCK_HEADING;
 if((uint32_t)(now-last_loop_ms)>ROBOT_MOTION_MAX_LOOP_GAP_MS)
   start_block|=D1_START_BLOCK_LOOP;
 /* A confirmed danger cannot become an automatic delayed launch. */
 const uint8_t hard_stop=(uint8_t)(sw2||ir||!sensors_ready()||
   (!ROBOT_CONTINUOUS_COURSE&&ROBOT_D1_FIXED_ROUTE_NO_TOF != 1U&&nav_safety.range_state[1]==NAV_RANGE_NEAR));
 if(D1Start_Update(now,sw1,hard_stop,start_block)){
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U && ROBOT_V53C1_EXECUTE_ENABLE == 1U && ROBOT_V53C1_START_ALIGNMENT_CONFIRMED == 1U
   MotionRuntime_Arm(&motion_runtime);
#if ROBOT_CONTINUOUS_COURSE
   uint8_t started=motion_runtime.state==MOTION_READY&&Continuous_Start(now);
   if(started){
     /* SW1 sets the map origin after the stationary sensor checks. Preserve
      * measured gyro bias, independent gyro totals and sample counters. */
     odometry_pose=(OdometryPose){0};
     SensorFusion_RebaseClock();
     odo_prev_l=prev_l;odo_prev_r=prev_r;t_odo=now;
     robot_telemetry.x_m=robot_telemetry.y_m=0.0f;
     robot_telemetry.heading_rad=robot_telemetry.heading_encoder_rad=0.0f;
     robot_telemetry.heading_fused_total_rad=0.0f;
     control_raw_offset=-fusion_diagnostics.heading_gyro_rad;
     R15GyroGuard_Reset(&gyro_guard);
     R162_Init();
   }
   D1Start_OnResult(started);
#else
   D1Start_OnResult((uint8_t)(motion_runtime.state==MOTION_READY &&
          V53C1_Start(now,control_heading())));
#endif
#else
   D1Start_OnResult(0U); /* fail closed even under abnormal config */
#endif
 }
 status_led_update();
 /* Measure controller-to-controller gap, not merely loop-start gap.
  * This captures work performed between consecutive control callbacks. */
 now=HAL_GetTick();
 const uint32_t control_gap=(uint32_t)(now-last_motion_update_ms);
 last_motion_update_ms=now;
 robot_telemetry.motion_control_gap_last_ms=control_gap;
 if(motion_runtime.state==MOTION_RUNNING || motion_runtime.state==MOTION_HOLD){
   if(control_gap>robot_telemetry.motion_control_gap_max_active_ms)
     robot_telemetry.motion_control_gap_max_active_ms=control_gap;
   const uint32_t age_ms=gyro_age(now);
   if(age_ms>robot_telemetry.motion_gyro_age_max_active_ms)
     robot_telemetry.motion_gyro_age_max_active_ms=age_ms;
 }
 /* Read counters after any blocking I2C work so PI uses current counts
  * and a matching control timestamp. Odometry still runs every 20 ms. */
 encoder_sample(now);
 if(!r166_mission_step(now,sw2,ir,control_gap)){
 if(mission_active() && !sensors_ready() && !sw2 && !ir){
   const uint8_t cause=robot_telemetry.r15.cause;
   MotionReason reason=MOTION_SENSOR_LINK;
   if(cause==R15_CAUSE_GYRO_STALE)reason=MOTION_GYRO;
   else if(cause==R15_CAUSE_GYRO_QUALITY || gyro_guard.fault!=R15_GYRO_OK)
     reason=MOTION_GYRO_QUALITY;
   MotionRuntime_SensorFault(&motion_runtime,reason,now,
        control_heading(),robot_telemetry.left_ticks,robot_telemetry.right_ticks);
 }
 uint8_t runtime_nav=nav_safety.decision;
 uint8_t verified_pivot=0U;
#if !ROBOT_CONTINUOUS_COURSE
 if(r162_snapshot.pivot_active&&motion_runtime.kind==MOTION_TURN&&
    (motion_runtime.state==MOTION_RUNNING||motion_runtime.state==MOTION_HOLD)){
  R162Input raw=r164_input(now);
  verified_pivot=R162_PivotFootprintSafe(&raw);
  if(!verified_pivot)runtime_nav=NAV_HOLD;
  else if(runtime_nav==NAV_HOLD&&R162_CanPivotWhileHeld(&raw))runtime_nav=NAV_CAUTION;
 }
#endif
 const float original_cap=motion_runtime.speed_cap_rpm;
 motion_runtime.speed_cap_rpm=r167_side_speed_cap(runtime_nav,now);
 MotionRuntime_Update(&motion_runtime,now,sw2,ir,
  r15_recent_tof_packets(now),
  (ROBOT_D1_FIXED_ROUTE_NO_TOF == 1U ? NAV_GO : runtime_nav),verified_pivot,
  sensors_ready(),gyro_age(now),
  control_heading(),robot_telemetry.left_ticks,
  robot_telemetry.right_ticks,control_gap);
 motion_runtime.speed_cap_rpm=original_cap;
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U
 uint8_t dynamic_owns=0;
 if(v53c1_snapshot.state==V53C1_STAGING_REACHED||v53c1_snapshot.state==V53C1_EXITING){
  R162Input exit_input=r164_input(now);
  exit_input.ir=(uint8_t)(exit_input.ir&&!permitted_line);
  dynamic_owns=R164_ExitUpdate(&exit_input,&motion_runtime,RobotApp_RequestTurnDeg,RobotApp_RequestForwardMm);
 }
 if(!dynamic_owns&&(v53c1_snapshot.current_segment>=2U || r162_snapshot.owns)){
 R162Input dyn=r164_input(now);
 dyn.ir=ir;
 uint32_t nav_start=HAL_GetTick();
 dynamic_owns=R162_Update(&dyn,&motion_runtime,RobotApp_RequestTurnDeg,RobotApp_RequestForwardMm);
 uint32_t nav_ms=HAL_GetTick()-nav_start;
 if(nav_ms>r162_snapshot.max_update_ms)r162_snapshot.max_update_ms=nav_ms;
 }
#if ROBOT_CONTINUOUS_COURSE
 if(!dynamic_owns){
   R162Input course=r164_input(now);
   course.ir=ir;
   Continuous_Update(&course,&motion_runtime,RobotApp_RequestTurnDeg);
 }
#else
 if(!dynamic_owns&&sensors_ready()&&!sw2&&!ir&&nav_safety.decision==NAV_GO&&
    v53c1_snapshot.current_segment>=2U&&v53c1_snapshot.phase==1U){
   R162Input raw=r164_input(now),world;
   uint8_t fresh=gyro_age(now)<=ROBOT_GYRO_MAX_AGE_MS&&
     fabsf(raw.gyro_consistency_deg)<=ROBOT_POSE_GYRO_CONSISTENCY_MAX_DEG;
   for(uint8_t k=0;k<3;k++)if(!raw.valid[k]||now-raw.stamp[k]>ROBOT_R162_FRESH_MS)fresh=0;
   if(fresh){
     uint8_t correction=0;
     if(r162_snapshot.calibrated){
       if(R162_TransformAnchored(&raw,&world)&&R165_SidesClear(&world))
         correction=V53C1_PreparePose(&motion_runtime,world.x,world.y,world.gyro_world_deg-raw.gyro_world_deg,r162_snapshot.scale);
     }else{
       /* Bounded odometry correction, not absolute localization. Keep the
        * existing clearance guards on unmeasured geometry and no A* actuation. */
       correction=V53C1_PreparePose(&motion_runtime,raw.x,raw.y,0,1.0f);
     }
     if(correction==2U){
       MotionRuntime_SensorFault(&motion_runtime,MOTION_REPLAN_FAILED,now,control_heading(),robot_telemetry.left_ticks,robot_telemetry.right_ticks);
       V53C1_RecoveryAbort(now,&motion_runtime,V1661_POSE_PATH_UNSAFE);
     }
   }
 }
 if(!dynamic_owns)
 V53C1_Update(now,&motion_runtime,sw2,ir,sensors_ready(),
  r15_recent_tof_packets(now),
  (ROBOT_D1_FIXED_ROUTE_NO_TOF == 1U ? NAV_GO : nav_safety.decision),
  control_heading(),
  RobotApp_RequestTurnDeg,RobotApp_RequestForwardMm,V53C1_EmergencyStop);
#endif
#endif
 } /* no motion/route dispatcher during mission recovery */
 robot_telemetry.motion_state=motion_runtime.state;
 robot_telemetry.motion_kind=motion_runtime.kind;
 robot_telemetry.motion_reason=motion_runtime.reason;

 robot_telemetry.motion_hold_count=motion_runtime.hold_count;
 robot_telemetry.motion_resume_count=motion_runtime.resume_count;
 robot_telemetry.motion_hold_ms=(motion_runtime.state==MOTION_HOLD)
  ?(uint32_t)(now-motion_runtime.hold_since_ms):0U;
 robot_telemetry.motion_target_deg=motion_runtime.target_deg;
 robot_telemetry.motion_actual_deg=motion_runtime.actual_deg;
 robot_telemetry.motion_target_mm=motion_runtime.target_mm;
 robot_telemetry.motion_actual_mm=motion_runtime.travel_mm;
 robot_telemetry.motion_left_ticks=motion_runtime.ticks_left;
 robot_telemetry.motion_right_ticks=motion_runtime.ticks_right;
 robot_telemetry.motion_target_rpm_left=motion_runtime.target_left_rpm;
 robot_telemetry.motion_target_rpm_right=motion_runtime.target_right_rpm;
 robot_telemetry.motion_actual_rpm_left=motion_runtime.measured_left_rpm;
 robot_telemetry.motion_actual_rpm_right=motion_runtime.measured_right_rpm;
 robot_telemetry.motor_pwm_left_permille=motion_runtime.pwm_left;
 robot_telemetry.motor_pwm_right_permille=motion_runtime.pwm_right;

 /* Read-only observer runs last, after motion and safety processing. */
 const uint32_t telemetry_now=HAL_GetTick();
 R14Telemetry_Update(telemetry_now,gyro_age(telemetry_now));
 /* Run one recovery step only after all control/abort work and telemetry. */
 r15_service(HAL_GetTick());
}
