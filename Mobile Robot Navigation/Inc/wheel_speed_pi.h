#ifndef WHEEL_SPEED_PI_H
#define WHEEL_SPEED_PI_H
#include <stdint.h>
typedef struct {
  float integral;
  float actual_rpm;
  float filtered_rpm;
  float target_rpm;
  float error_rpm;
  int16_t pwm;
  uint8_t saturated;
  uint8_t boost_done;
  float boost_elapsed_s;
} WheelSpeedPI;
void WheelSpeedPI_Reset(WheelSpeedPI *s);
void WheelSpeedPI_Update(WheelSpeedPI *s, float target_rpm, float measured_rpm,
                         float dt_s, float pwm_floor);
#endif
