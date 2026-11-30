#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <stdint.h>
/* Single physically tested PB8/PB9 TIM4 PWM path. */
void MotorControl_Init(void);
void MotorControl_Stop(void);
/* Returns 1 only when the compile-time motion interlock is armed and the
   request is within the measured +/-300 permille cap. */
uint8_t MotorControl_SetDuty(int16_t left_permille,int16_t right_permille);
/* Latched audit of the exact physical motor path (TIM4 CCR3/CCR4).
 * Read after running without reset; current CCR values may already be zero. */
typedef struct {
 volatile uint32_t init_count, pwm_start_failures, attempts, accepted, rejected, stop_count;
 volatile int16_t requested_left, requested_right, applied_left, applied_right;
 volatile int16_t peak_left, peak_right;
 volatile uint32_t last_write_ms;
 volatile uint16_t tim4_arr, ccr3_right, ccr4_left;
 volatile uint8_t tim4_enabled, ch3_enabled, ch4_enabled, ain1, ain2, bin1, bin2;
} MotorBridgeSnapshot;
extern volatile MotorBridgeSnapshot motor_bridge_snapshot;
#endif
