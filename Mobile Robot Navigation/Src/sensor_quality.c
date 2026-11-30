#include "sensor_quality.h"
#include <string.h>
SensorQualityChannel sensor_quality[3];
static uint16_t median3(uint16_t a,uint16_t b,uint16_t c)
{
  if(a>b) {uint16_t t=a;a=b;b=t;}
  if(b>c) {uint16_t t=b;b=c;c=t;}
  if(a>b) {uint16_t t=a;a=b;b=t;}
  return b;
}
void SensorQuality_Reset(void) { memset(sensor_quality,0,sizeof sensor_quality); }
void SensorQuality_OnValid(uint8_t slot,uint16_t mm,uint32_t timestamp_ms)
{
  if(slot>=3U || mm==0U) return;
  SensorQualityChannel *q=&sensor_quality[slot];
  q->raw_mm=mm;
  q->history[q->write_index]=mm;
  q->write_index=(uint8_t)((q->write_index+1U)%3U);
  if(q->count<3U) q->count++;
  if(q->count==3U) q->filtered_mm=median3(q->history[0],q->history[1],q->history[2]);
  else if(q->count==2U) q->filtered_mm=(uint16_t)(((uint32_t)q->history[0]+q->history[1])/2U);
  else q->filtered_mm=mm;
  q->last_valid_ms=timestamp_ms;
  q->valid_samples++;
  q->valid=1U;
}
void SensorQuality_OnReject(uint8_t slot)
{
  if(slot>=3U)return;
  sensor_quality[slot].rejected_samples++;
  /* A rejected measurement is not evidence of free space, and does not enter the median. */
  sensor_quality[slot].valid=0U;
}
void SensorQuality_UpdateFreshness(uint32_t now_ms,uint32_t stale_limit_ms)
{
  for(uint8_t i=0;i<3U;i++) {
    SensorQualityChannel *q=&sensor_quality[i];
    if(q->valid_samples==0U || (uint32_t)(now_ms-q->last_valid_ms)>stale_limit_ms) {
      if(q->valid) {q->stale_events++;q->valid=0U;}
    }
  }
}
