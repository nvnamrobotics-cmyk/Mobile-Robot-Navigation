#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H
#include <stdint.h>
/* V3.1 diagnostics: independent gyro integration, timestamps and sample-gap accounting. */
typedef struct {
  volatile float heading_gyro_rad;       /* unwrapped: integrated only over valid sample intervals */
  volatile float last_gyro_delta_rad;
  volatile float last_fused_delta_rad;
  volatile uint32_t gyro_dt_ms;
  volatile uint32_t gyro_sample_count;
  volatile uint32_t gyro_missed_count;    /* estimated missed 10ms sample slots */
  volatile uint32_t gyro_gap_count;       /* samples following >maximum gap */
  volatile uint32_t gyro_max_gap_ms;
  volatile uint32_t gyro_covered_ms;      /* covered in most recent odometry step */
  volatile uint8_t gyro_coverage_pct;
  volatile uint8_t used_gyro;
  volatile float kalman_gain, kalman_variance; /* incremental yaw variance rad^2 */
} FusionDiagnostics;
extern FusionDiagnostics fusion_diagnostics;
void SensorFusion_Reset(void);
/* Discard unintegrated samples across a sensor restart; keep measured heading. */
void SensorFusion_RebaseClock(void);
/* Call ONLY on successful real MPU6050 reading, after bias compensation. */
void SensorFusion_PushGyro(float omega_rad_s, uint32_t timestamp_ms);
/* Called each odometry step; always consumes accumulated gyro increments. */
float SensorFusion_FuseYaw(float encoder_delta_rad, uint32_t odometry_dt_ms,
                           uint8_t imu_online, uint32_t gyro_age_ms);
#endif
