#ifndef ODOMETRY_H
#define ODOMETRY_H
#include <stdint.h>
typedef struct {
  float x_m,y_m,heading_rad;
  float heading_encoder_rad; /* unwrapped raw encoder-only total */
  float heading_fused_total_rad; /* unwrapped fused total */
  float left_step_m,right_step_m;
  float ds_m,dtheta_enc_rad,dtheta_fused_rad;
  uint32_t updates;
  uint8_t used_gyro;
} OdometryPose;
extern OdometryPose odometry_pose;
void Odometry_Reset(float x_m,float y_m,float heading_rad);
void Odometry_Step(int16_t raw_left, int16_t raw_right, uint32_t dt_ms,
                   uint8_t gyro_healthy, uint32_t gyro_age_ms);
#endif
