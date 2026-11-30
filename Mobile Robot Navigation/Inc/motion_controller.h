#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H
#include <stdint.h>
/* Encoder distance + gyro heading correction; signed turns are handled by
 * motion_runtime.c using the verified V4.3.2 PI turn law. */
typedef struct {
  uint8_t reached;
  float target_distance_mm,distance_mm,remaining_mm,angle_rad;
  float target_left_rpm,target_right_rpm;
} MotionController;
void MotionController_BeginDistance(MotionController *m,float distance_mm);
void MotionController_Update(MotionController *m,float left_m,float right_m,
                             float delta_gyro_rad);
#endif
