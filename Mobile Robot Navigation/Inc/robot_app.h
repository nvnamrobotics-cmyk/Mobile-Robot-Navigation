#ifndef ROBOT_APP_H
#define ROBOT_APP_H
#include <stdint.h>
/* R15 sensor recovery telemetry. Numbers are stable on the BLE wire. */
typedef enum {
 R15_SENSOR_UNINIT=0,R15_SENSOR_WAIT_STILL=1,R15_SENSOR_BUS_CLEAR=2,
 R15_SENSOR_MPU_CONFIG=3,R15_SENSOR_TOF_INIT=4,R15_SENSOR_CALIBRATE=5,
 R15_SENSOR_VERIFY=6,R15_SENSOR_READY=7,R15_SENSOR_BACKOFF=8,R15_SENSOR_FAILED=9,
 R1661_SENSOR_FAST_CHECK=10,R1661_SENSOR_FAST_SAMPLE=11
} R15SensorState;
typedef enum {
 R15_CAUSE_NONE=0,R15_CAUSE_BOOT=1,R15_CAUSE_GYRO_STALE=2,
 R15_CAUSE_MPU_OFFLINE=3,R15_CAUSE_TOF_OFFLINE=4,R15_CAUSE_GYRO_QUALITY=5,R1661_CAUSE_RANGE_STALE=6
} R15SensorCause;
typedef struct {
 volatile uint8_t state,cause,gyro_trusted,quality_fault,last_result;
 volatile uint8_t i2c_source,i2c_lines,i2c_state,bus_lines_after;
 volatile uint16_t calibration_samples,calibration_span_raw;
 volatile uint32_t attempts,successes,failures,i2c_failures,i2c_error,i2c_error_mask;
 volatile uint32_t fault_time_ms,fault_gyro_age_ms;
 /* Last observed I2C class: 1 NACK, 2 timeout, 3 SDA low,
  * 4 SCL low/both low, 5 wrong START, 6 other, 7 MPU config mismatch. */
 volatile uint8_t i2c_fault_class;
 volatile uint32_t fast_attempts,fast_successes,fast_fallbacks;
 volatile uint16_t fault_front_mm;
 volatile uint8_t fault_front_valid;
 volatile float calibration_std_dps,gyro_encoder_error_deg;
 volatile float fault_gyro_encoder_error_deg;
} R15SensorDiagnostics;
/* Live Expressions: stable production state, no synthetic TEST/SHADOW fields. */
typedef struct {
 volatile int32_t left_ticks,right_ticks;

 volatile float x_m,y_m,heading_rad,heading_encoder_rad,heading_gyro_rad;
 volatile float heading_fused_total_rad,gyro_z_rads;
 volatile uint8_t mpu_online;
 volatile int16_t gyro_raw_z,gyro_bias_raw;
 volatile uint32_t gyro_read_failures,gyro_sample_count;
 volatile uint32_t gyro_gap_count,gyro_max_gap_ms;

 volatile uint16_t distance_mm[3];
 volatile uint8_t tof_valid[3],tof_online[3];
 volatile uint32_t tof_age_ms[3],tof_reject_count[3];
 volatile uint32_t tof_max_block_ms;
 volatile uint8_t line_left,line_right,fault;
 volatile uint8_t nav_state,nav_range_state[3],nav_ir_confirmed[2];

 volatile uint8_t motion_state,motion_kind,motion_reason;

 volatile uint32_t motion_hold_count,motion_resume_count,motion_hold_ms;
 volatile float motion_target_deg,motion_actual_deg,motion_target_mm,motion_actual_mm;
 volatile int32_t motion_left_ticks,motion_right_ticks;
 volatile float motion_target_rpm_left,motion_target_rpm_right;
 volatile float motion_actual_rpm_left,motion_actual_rpm_right;
 volatile int16_t motor_pwm_left_permille,motor_pwm_right_permille;

 /* D1 dispatch rejection trace retained after STOP/ABORT; not a motor command. */
 volatile uint8_t motion_request_last_reject;

 volatile uint32_t motion_request_reject_count;

 /* D1-R3: all times in HAL_GetTick milliseconds.  Max-active counters
  * record control timing only while RUNNING or HOLD (not debugger at boot). */

 volatile uint32_t motion_control_gap_last_ms;
 volatile uint32_t motion_control_gap_max_active_ms;
 volatile uint32_t motion_gyro_age_max_active_ms;
 volatile uint8_t sw1_pressed,sw2_pressed;

 R15SensorDiagnostics r15;
 /* R16.6 telemetry; state 0 idle, 1 recovering, 2 clearance,
  * 3 resumed, 4 failed (latched until reset), 5 recovery replan. */
 volatile uint32_t mission_recovery_state,mission_pauses,mission_resumes;
 volatile uint32_t mission_pause_start_ms,mission_pause_end_ms,mission_pause_total_ms;
 volatile float mission_drift_mm,mission_drift_deg;
} RobotTelemetry;
extern RobotTelemetry robot_telemetry;
void RobotApp_Init(void);
void RobotApp_Loop(void);
/* V5.3 must check output gate, arena, clearance and heading before calling.
 * Only valid after a fresh SW1 edge arms the current session. */
uint8_t RobotApp_RequestTurnDeg(float signed_degrees);
uint8_t RobotApp_RequestForwardMm(float positive_mm,float target_heading_rad);
#endif
