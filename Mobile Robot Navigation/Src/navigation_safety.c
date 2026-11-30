#include "navigation_safety.h"
#include "robot_config.h"
#include <string.h>
static uint8_t elapsed(uint32_t now,uint32_t t,uint32_t delta) {return (uint32_t)(now-t)>=delta;}
void NavigationSafety_Init(NavigationSafety *n,uint32_t now)
{
  memset(n,0,sizeof(*n));
  for(uint8_t i=0;i<2;i++) {n->ir_since_ms[i]=now;n->ir_released_ms[i]=now;}
  for(uint8_t i=0;i<3;i++) n->range_state[i]=NAV_RANGE_LOST;
  n->decision=NAV_HOLD;
}
void NavigationSafety_IR(NavigationSafety *n,uint8_t left,uint8_t right,uint32_t now)
{
  const uint8_t raw[2]={left,right};
  for(uint8_t i=0;i<2;i++) {
    if(raw[i]!=n->ir_prev[i]) {
      n->ir_prev[i]=raw[i];
      if(raw[i]) n->ir_since_ms[i]=now;
      else n->ir_released_ms[i]=now;
    }
    if(raw[i] && !n->ir_confirmed[i] && elapsed(now,n->ir_since_ms[i],ROBOT_V51_IR_CONFIRM_MS)) {
      n->ir_confirmed[i]=1;
      n->boundary_events++;
    }
    if(!raw[i] && n->ir_confirmed[i] && elapsed(now,n->ir_released_ms[i],ROBOT_V51_IR_RELEASE_MS))
      n->ir_confirmed[i]=0;
  }
}
/* Keep range observations independent from the motion policy. The legacy
 * policy confirms near reports before latching the forward hold. */
void NavigationSafety_ToF(NavigationSafety *n,uint8_t id,uint8_t online,uint8_t packet_received,
                          uint8_t status,uint16_t mm,uint32_t now)
{
  if(id>=3U)return;
  if(!online) {
    if(n->range_state[id]!=NAV_RANGE_NEAR)n->range_state[id]=NAV_RANGE_LOST;
    if(id==1U)n->front_release_streak=0U;
    return;
  }
  if(!packet_received)return;
  if(id==1U && elapsed(now,n->last_packet_ms[id],ROBOT_TOF_STALE_TIMEOUT_MS))
    n->front_release_streak=0U;
  n->last_packet_ms[id]=now;
  if(status!=0U || mm==0U || mm>ROBOT_TOF_MAX_VALID_MM) {
    if(ROBOT_CONTINUOUS_COURSE||n->range_state[id]!=NAV_RANGE_NEAR)
      n->range_state[id]=NAV_RANGE_UNKNOWN;
    if(id==1U)n->front_release_streak=0U;
    n->uncertain_events++;
    return;
  }
  if(id!=1U){n->range_state[id]=NAV_RANGE_CLEAR;return;}
#if ROBOT_CONTINUOUS_COURSE
  n->front_soft_near_streak=mm<ROBOT_FRONT_STOP_MM;
  n->front_soft_near_last_ms=now;
  n->range_state[id]=n->front_soft_near_streak?NAV_RANGE_NEAR:NAV_RANGE_CLEAR;
  n->near_events+=n->front_soft_near_streak;
  return;
#endif
  if(mm<=ROBOT_V51_FRONT_HARD_STOP_MM) {
    n->range_state[1]=NAV_RANGE_NEAR;
    n->front_soft_near_streak=0U;
    n->front_release_streak=0U;
    n->near_events++;
    return;
  }
  if(mm<ROBOT_FRONT_STOP_MM){
    n->front_release_streak=0U;
    if(n->range_state[1]==NAV_RANGE_NEAR){
      n->near_events++;return;
    }
    if(n->front_soft_near_streak==0U ||
       (uint32_t)(now-n->front_soft_near_last_ms)>120U)
      n->front_soft_near_streak=1U;
    else if(n->front_soft_near_streak<2U)
      n->front_soft_near_streak++;
    n->front_soft_near_last_ms=now;
    if(n->front_soft_near_streak>=2U){
      n->range_state[1]=NAV_RANGE_NEAR;
      n->near_events++;
    }else{
      n->range_state[1]=NAV_RANGE_UNKNOWN; /* CAUTION while confirming */
      n->uncertain_events++;
    }
    return;
  }
  n->front_soft_near_streak=0U;
  if(n->range_state[1]==NAV_RANGE_NEAR &&
     mm<ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM){
    n->front_release_streak=0U;
    return; /* cannot release a confirmed obstacle on a marginal ray */
  }
  if(n->range_state[1]==NAV_RANGE_NEAR) {
    if(++n->front_release_streak<2U)return; /* require two clear rays */
  }
  n->front_release_streak=0U;
  n->range_state[1]=NAV_RANGE_CLEAR;
}
void NavigationSafety_EvaluateLine(NavigationSafety *n,uint32_t now,uint8_t permitted_line)
{
  if(!permitted_line&&(n->ir_confirmed[0] || n->ir_confirmed[1])) {n->decision=NAV_HOLD;return;}
  if(n->last_packet_ms[1]==0U || elapsed(now,n->last_packet_ms[1],ROBOT_V51_TOF_PACKET_TIMEOUT_MS)) {
    if(n->range_state[1]!=NAV_RANGE_NEAR)n->range_state[1]=NAV_RANGE_LOST;
    n->front_release_streak=0U;
    n->decision=NAV_HOLD;
    return;
  }
  if((!ROBOT_CONTINUOUS_COURSE&&n->range_state[1]==NAV_RANGE_NEAR)||n->range_state[1]==NAV_RANGE_LOST) {
    n->decision=NAV_HOLD;return;
  }
  /* Close reports reduce speed. Keep a recent caution across a missed echo. */
  n->decision=n->front_soft_near_streak&&
    (!ROBOT_CONTINUOUS_COURSE||!elapsed(now,n->front_soft_near_last_ms,ROBOT_R162_FRESH_MS))
    ?NAV_CAUTION:NAV_GO;
}

void NavigationSafety_Evaluate(NavigationSafety *n,uint32_t now){NavigationSafety_EvaluateLine(n,now,0U);}
