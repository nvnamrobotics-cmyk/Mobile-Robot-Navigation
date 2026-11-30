#ifndef SENSOR_QUALITY_H
#define SENSOR_QUALITY_H
#include <stdint.h>
/* V3.3: each sensor keeps last 3 NEW valid measurements; stale data never filtered as new. */
typedef struct {
  uint16_t raw_mm;
  uint16_t filtered_mm;
  uint16_t history[3];
  uint32_t last_valid_ms;
  uint32_t valid_samples;
  uint32_t rejected_samples;
  uint32_t stale_events;
  uint8_t count;
  uint8_t write_index;
  uint8_t valid;
} SensorQualityChannel;
extern SensorQualityChannel sensor_quality[3];
void SensorQuality_Reset(void);
void SensorQuality_OnValid(uint8_t slot, uint16_t mm, uint32_t timestamp_ms);
void SensorQuality_OnReject(uint8_t slot);
void SensorQuality_UpdateFreshness(uint32_t now_ms, uint32_t stale_limit_ms);
#endif
