#include "r15_gyro_guard.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
#define RAW_PER_DPS 131.0f

void R15Calibration_Reset(R15Calibration *c)
{
  memset(c,0,sizeof(*c));
  c->min=INT16_MAX;c->max=INT16_MIN;
}
void R15Calibration_Add(R15Calibration *c,int16_t raw)
{
  if(c->count==UINT16_MAX)return;
  if(raw<c->min)c->min=raw;
  if(raw>c->max)c->max=raw;
  c->count++;
  const float delta=(float)raw-c->mean;
  c->mean+=delta/(float)c->count;
  c->m2+=delta*((float)raw-c->mean);
}
float R15Calibration_StdDps(const R15Calibration *c)
{
  return c->count>1U?sqrtf(fmaxf(0.0f,c->m2/(float)(c->count-1U)))/RAW_PER_DPS:0.0f;
}
uint8_t R15Calibration_Valid(const R15Calibration *c)
{
  const float span=(float)((int32_t)c->max-(int32_t)c->min)/RAW_PER_DPS;
  return (uint8_t)(c->count>=ROBOT_R15_CAL_SAMPLES && c->max>c->min &&
      isfinite(c->mean) && fabsf(c->mean)/RAW_PER_DPS<=ROBOT_R15_CAL_MAX_BIAS_DPS &&
      R15Calibration_StdDps(c)<=ROBOT_R15_CAL_MAX_STD_DPS &&
      span<=ROBOT_R15_CAL_MAX_SPAN_DPS);
}
void R15GyroGuard_Reset(R15GyroGuard *g){memset(g,0,sizeof(*g));}
void R15GyroGuard_Latch(R15GyroGuard *g,R15GyroFault fault)
{
  if(g->fault==R15_GYRO_OK)g->fault=(uint8_t)fault;
}
static void reference(R15GyroGuard *g,uint32_t now,uint8_t active,
                      uint32_t command,float gyro,float encoder)
{
  g->initialized=1U;g->active=active;g->command_ms=command;
  g->reference_ms=now;g->gyro_start=gyro;g->encoder_start=encoder;
  g->mismatch_pending=0U;g->error_deg=0.0f;
}
void R15GyroGuard_Update(R15GyroGuard *g,uint32_t now,uint8_t active,
                         uint32_t command_ms,float gyro_deg,float encoder_deg)
{
  if(g->fault!=R15_GYRO_OK)return;
  if(!isfinite(gyro_deg)||!isfinite(encoder_deg)){
    R15GyroGuard_Latch(g,R15_GYRO_NONFINITE);return;
  }
  if(!g->initialized || g->active!=active || (active && g->command_ms!=command_ms)){
    reference(g,now,active,command_ms,gyro_deg,encoder_deg);return;
  }
  const float gyro=gyro_deg-g->gyro_start;
  const float encoder=encoder_deg-g->encoder_start;
  const uint32_t span=(uint32_t)(now-g->reference_ms);
  g->error_deg=gyro-encoder;
  if(!active){
    /* Only evaluate stationary drift when the encoder yaw is stable. */
    if(fabsf(encoder)>1.0f){
      reference(g,now,active,command_ms,gyro_deg,encoder_deg);return;
    }
    if(span>=ROBOT_R15_STILL_MS && fabsf(gyro)>ROBOT_R15_GYRO_IDLE_DRIFT_DEG){
      R15GyroGuard_Latch(g,R15_GYRO_IDLE_DRIFT);return;
    }
    if(span>=ROBOT_R15_GYRO_IDLE_WINDOW_MS)
      reference(g,now,active,command_ms,gyro_deg,encoder_deg);
    return;
  }
  if(span>=100U && fabsf(encoder)>=ROBOT_R15_GYRO_FROZEN_ENCODER_DEG &&
      fabsf(gyro)<=ROBOT_R15_GYRO_FROZEN_DELTA_DEG){
    R15GyroGuard_Latch(g,R15_GYRO_FROZEN);return;
  }
  const float error=fabsf(g->error_deg);
  if(span>=100U && error>=ROBOT_R15_GYRO_DISAGREE_HARD_DEG){
    R15GyroGuard_Latch(g,R15_GYRO_DIVERGENCE);return;
  }
  if(error>=ROBOT_R15_GYRO_DISAGREE_DEG){
    if(!g->mismatch_pending){g->mismatch_pending=1U;g->mismatch_ms=now;}
    else if((uint32_t)(now-g->mismatch_ms)>=ROBOT_R15_GYRO_DISAGREE_CONFIRM_MS)
      R15GyroGuard_Latch(g,R15_GYRO_DIVERGENCE);
  }else g->mismatch_pending=0U;
}
