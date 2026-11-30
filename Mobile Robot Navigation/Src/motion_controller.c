#include "motion_controller.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>
static float clamp(float x,float a,float b) { return x<a?a:(x>b?b:x); }
void MotionController_BeginDistance(MotionController *m,float mm)
{
  memset(m,0,sizeof(*m));m->target_distance_mm=mm;
}
void MotionController_Update(MotionController *m,float left_m,float right_m,
                             float delta_gyro_rad)
{
  const float base=ROBOT_V43_CRUISE_RPM;
  m->distance_mm=500.0f*(left_m+right_m);
  m->angle_rad=delta_gyro_rad;
  m->remaining_mm=m->target_distance_mm-m->distance_mm;
  m->target_left_rpm=0.0f;
  m->target_right_rpm=0.0f;
  if(m->reached)return;
  if(m->remaining_mm<=ROBOT_V43_DISTANCE_TOL_MM){m->reached=1U;return;}
  /* Short approach at a speed above the low-speed stick-slip region. */
  float speed=clamp(base*(m->remaining_mm/ROBOT_V431_APPROACH_DECEL_MM),
       ROBOT_V431_APPROACH_MIN_RPM,base);
  float steer=clamp(ROBOT_V43_HEADING_KP_RPM_RAD*m->angle_rad,
       -ROBOT_V43_HEADING_CORRECTION_MAX_RPM,ROBOT_V43_HEADING_CORRECTION_MAX_RPM);
  m->target_left_rpm=clamp(speed+steer,0.0f,base);
  m->target_right_rpm=clamp(speed-steer,0.0f,base);
}
