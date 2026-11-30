#include "odometry.h"
#include "robot_config.h"
#include "sensor_fusion.h"
#include <math.h>
OdometryPose odometry_pose;
#define TWO_PI 6.2831853071795864769f
#define PI 3.14159265358979323846f
static float wrap_pi(float a)
{
  while (a>PI) a-=TWO_PI;
  while (a< -PI) a+=TWO_PI;
  return a;
}
void Odometry_Reset(float x,float y,float theta)
{
  odometry_pose=(OdometryPose){0};
  odometry_pose.x_m=x;
  odometry_pose.y_m=y;
  odometry_pose.heading_rad=wrap_pi(theta);
  odometry_pose.heading_encoder_rad=theta;
  odometry_pose.heading_fused_total_rad=theta;
  SensorFusion_Reset();
}
void Odometry_Step(int16_t raw_l,int16_t raw_r,uint32_t dt_ms,
                   uint8_t healthy,uint32_t gyro_age)
{
  const float m_per_count_l=(TWO_PI*ROBOT_WHEEL_RADIUS_M)/ROBOT_ENCODER_LEFT_CPR;
  const float m_per_count_r=(TWO_PI*ROBOT_WHEEL_RADIUS_M)/ROBOT_ENCODER_RIGHT_CPR;
  const float dl=(float)(raw_l*ROBOT_ENCODER_LEFT_POLARITY)*m_per_count_l;
  const float dr=(float)(raw_r*ROBOT_ENCODER_RIGHT_POLARITY)*m_per_count_r;
  const float ds=(dl+dr)*0.5f;
  const float de=(dr-dl)/ROBOT_WHEEL_BASE_M;
  const float df=SensorFusion_FuseYaw(de,dt_ms,healthy,gyro_age);
  const float theta_mid=odometry_pose.heading_rad+0.5f*df;
  odometry_pose.x_m+=ds*cosf(theta_mid);
  odometry_pose.y_m+=ds*sinf(theta_mid);
  odometry_pose.heading_rad=wrap_pi(odometry_pose.heading_rad+df);
  odometry_pose.heading_encoder_rad+=de;
  odometry_pose.heading_fused_total_rad+=df;
  odometry_pose.left_step_m=dl;
  odometry_pose.right_step_m=dr;
  odometry_pose.ds_m=ds;
  odometry_pose.dtheta_enc_rad=de;
  odometry_pose.dtheta_fused_rad=df;
  odometry_pose.used_gyro=fusion_diagnostics.used_gyro;
  odometry_pose.updates++;
}
