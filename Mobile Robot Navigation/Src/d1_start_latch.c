#include "d1_start_latch.h"
#include <string.h>
D1StartSnapshot d1_start_snapshot;
void D1Start_Init(void){
 memset(&d1_start_snapshot,0,sizeof(d1_start_snapshot));
 /* Require release after reset to prevent held-at-boot button starts. */
 d1_start_snapshot.sw1_previous=1U;
 d1_start_snapshot.state=D1_START_WAIT_RELEASE;
}
uint8_t D1Start_Update(uint32_t now,uint8_t sw1,uint8_t hard_stop,
                       uint16_t block_mask){
 D1StartSnapshot *s=&d1_start_snapshot;
 s->sw1_current=sw1;
 if(!sw1){
   s->sw1_released=1U;
   if(s->state==D1_START_WAIT_RELEASE)s->state=D1_START_IDLE;
 }
 const uint8_t fresh_press=(uint8_t)(sw1 && !s->sw1_previous && s->sw1_released);
 s->sw1_previous=sw1;
 if(fresh_press){
   s->sw1_edges++;
   s->last_sw1_ms=now;
   if(s->state!=D1_START_ACCEPTED && !s->pending){
     s->pending=1U;s->request_ms=now;
     s->countdown_active=0U;s->countdown_ms=0U;s->release_timing=0U;
     s->pending_age_ms=0U;s->last_block_mask=0U;
     s->state=D1_START_PENDING;
   }
 }
 if(!s->pending)return 0U;
 s->pending_age_ms=(uint32_t)(now-s->request_ms);
 s->gate_checks++;
 s->last_block_mask=block_mask;
 s->block_seen_mask|=block_mask;
 /* A blocked preflight may wait briefly. Once the LED acknowledges the
  * request, any start veto cancels it and requires a fresh press. */
 if(hard_stop||(s->countdown_active&&block_mask!=0U)){
   s->pending=0U;s->countdown_active=0U;
   s->state=D1_START_CANCELLED;s->hard_cancels++;
   return 0U;
 }
 if(s->countdown_active)s->countdown_ms=(uint32_t)(now-s->countdown_start_ms);
 uint32_t wait_age=s->countdown_active?s->countdown_ms:s->pending_age_ms;
 if(wait_age>D1_START_PENDING_TIMEOUT_MS){
   s->pending=0U;s->countdown_active=0U;
   s->state=D1_START_EXPIRED;s->timeouts++;
   return 0U;
 }
 if(block_mask!=0U)return 0U;
 if(!s->countdown_active){
   s->countdown_active=1U;
   s->countdown_start_ms=now;
   s->countdown_ms=0U;
 }
 if(sw1)s->release_timing=0U;
 else if(!s->release_timing){
   s->release_timing=1U;s->release_ms=now;
 }
 if(s->countdown_ms<D1_START_COUNTDOWN_MS||!s->release_timing||
    (uint32_t)(now-s->release_ms)<D1_START_RELEASE_STABLE_MS)return 0U;
 s->pending=0U;s->countdown_active=0U;
 s->start_attempts++;
 return 1U;
}
void D1Start_OnResult(uint8_t accepted){
 D1StartSnapshot *s=&d1_start_snapshot;
 if(accepted){s->state=D1_START_ACCEPTED;s->starts_accepted++;}
 else{
   s->state=D1_START_REJECTED;s->starts_rejected++;
   s->last_block_mask=D1_START_BLOCK_ROUTE_START;
   s->block_seen_mask|=D1_START_BLOCK_ROUTE_START;
 }
}
