#ifndef R15_GYRO_GUARD_H
#define R15_GYRO_GUARD_H
#include <stdint.h>
typedef enum {
  R15_GYRO_OK=0, R15_GYRO_FROZEN=1, R15_GYRO_DIVERGENCE=2,
  R15_GYRO_IDLE_DRIFT=3, R15_GYRO_GAP=4, R15_GYRO_NONFINITE=5
} R15GyroFault;
typedef struct {
  uint16_t count;
  int16_t min,max;
  float mean,m2;
} R15Calibration;
void R15Calibration_Reset(R15Calibration *c);
void R15Calibration_Add(R15Calibration *c,int16_t raw);
float R15Calibration_StdDps(const R15Calibration *c);
uint8_t R15Calibration_Valid(const R15Calibration *c);
typedef struct {
  uint8_t initialized,active,mismatch_pending,fault;
  uint32_t command_ms,reference_ms,mismatch_ms;
  float gyro_start,encoder_start,error_deg;
} R15GyroGuard;
void R15GyroGuard_Reset(R15GyroGuard *g);
/* Angles are independent unwrapped gyro and encoder estimates in degrees. */
void R15GyroGuard_Update(R15GyroGuard *g,uint32_t now,uint8_t active,
                         uint32_t command_ms,float gyro_deg,float encoder_deg);
void R15GyroGuard_Latch(R15GyroGuard *g,R15GyroFault fault);
#endif
