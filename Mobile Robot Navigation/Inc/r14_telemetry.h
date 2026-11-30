#ifndef R14_TELEMETRY_H
#define R14_TELEMETRY_H
#include <stdint.h>

void R14Telemetry_Init(uint32_t now);
void R14Telemetry_RecordRange(uint8_t sensor,uint8_t status,uint16_t raw_mm);
void R14Telemetry_Update(uint32_t now,uint32_t gyro_age_ms);
#endif
