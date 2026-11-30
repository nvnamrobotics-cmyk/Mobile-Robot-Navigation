#include "sensor_fusion.h"
#include "robot_config.h"

#include <math.h>
#include <string.h>

FusionDiagnostics fusion_diagnostics;

static uint8_t initialized;
static uint32_t last_sample_ms;
static float last_omega;
static float pending_gyro_rad;
static uint32_t pending_covered_ms;

#define NOMINAL_IMU_MS 10U
#define MAX_VALID_GYRO_GAP_MS ROBOT_R15_GYRO_INTEGRATION_GAP_MS

void SensorFusion_Reset(void)
{
  memset(&fusion_diagnostics, 0, sizeof fusion_diagnostics);
  initialized = 0U;
  last_sample_ms = 0U;
  last_omega = 0.0f;
  pending_gyro_rad = 0.0f;
  pending_covered_ms = 0U;
}

void SensorFusion_RebaseClock(void)
{
  initialized = 0U;
  last_sample_ms = 0U;
  last_omega = 0.0f;
  pending_gyro_rad = 0.0f;
  pending_covered_ms = 0U;
}

void SensorFusion_PushGyro(float omega_rad_s, uint32_t timestamp_ms)
{
  if (!isfinite(omega_rad_s)) return;

  fusion_diagnostics.gyro_sample_count++;
  if (initialized) {
    uint32_t dt = timestamp_ms - last_sample_ms;
    fusion_diagnostics.gyro_dt_ms = dt;

    if (dt > (NOMINAL_IMU_MS + NOMINAL_IMU_MS / 2U)) {
      fusion_diagnostics.gyro_missed_count +=
          (dt + NOMINAL_IMU_MS / 2U) / NOMINAL_IMU_MS - 1U;
    }
    if (dt > fusion_diagnostics.gyro_max_gap_ms) {
      fusion_diagnostics.gyro_max_gap_ms = dt;
    }

    if (dt > 0U && dt <= MAX_VALID_GYRO_GAP_MS) {
      /* Trapezoid integration over a valid gyro interval. */
      float dtheta = 0.5f * (last_omega + omega_rad_s) *
                     ((float)dt * 0.001f);
      fusion_diagnostics.heading_gyro_rad += dtheta;
      pending_gyro_rad += dtheta;
      pending_covered_ms += dt;
    } else if (dt > MAX_VALID_GYRO_GAP_MS) {
      fusion_diagnostics.gyro_gap_count++;
    }
  }

  initialized = 1U;
  last_sample_ms = timestamp_ms;
  last_omega = omega_rad_s;
}

float SensorFusion_FuseYaw(float encoder_delta_rad, uint32_t odometry_dt_ms,
                           uint8_t imu_online, uint32_t gyro_age_ms)
{
  uint32_t covered = pending_covered_ms;
  float gyro = pending_gyro_rad;
  pending_covered_ms = 0U;
  pending_gyro_rad = 0.0f;

  fusion_diagnostics.gyro_covered_ms = covered;
  fusion_diagnostics.last_gyro_delta_rad = gyro;
  fusion_diagnostics.used_gyro = 0U;
  fusion_diagnostics.gyro_coverage_pct = 0U;

  /* Estimate the yaw increment using the encoder prediction
   * and the gyro observation over the covered interval. */
  float fused = encoder_delta_rad;
  const float step = fmaxf(0.05f, (float)odometry_dt_ms / 20.0f);
  const float q = ROBOT_R166_KALMAN_Q * step;
  fusion_diagnostics.kalman_gain = 0.0f;
  fusion_diagnostics.kalman_variance = q;

  if (odometry_dt_ms > 0U && imu_online &&
      gyro_age_ms <= ROBOT_GYRO_MAX_AGE_MS) {
    /* Scale the gyro angle when its interval exceeds the odometry interval. */
    const float ratio = (float)covered / (float)odometry_dt_ms;
    if (ratio > 1.0f) {
      gyro /= ratio;
    }
    const float coverage = fminf(1.0f, ratio);

    if (coverage > 0.0f && isfinite(gyro)) {
      const float r = ROBOT_R166_KALMAN_R * step;
      const float k = q * coverage / (coverage * coverage * q + r);
      fused += k * (gyro - coverage * encoder_delta_rad);

      fusion_diagnostics.kalman_gain = k * coverage;
      fusion_diagnostics.kalman_variance = (1.0f - k * coverage) * q;
      fusion_diagnostics.used_gyro = 1U;
      fusion_diagnostics.gyro_coverage_pct =
          (uint8_t)(coverage * 100.0f + 0.5f);
    }
  }

  fusion_diagnostics.last_fused_delta_rad = fused;
  return fused;
}
