#ifndef MOTION_RUNTIME_H
#define MOTION_RUNTIME_H
#include <stdint.h>
#include "wheel_speed_pi.h"
#include "motion_controller.h"
/* Runtime engine accepts signed turns (+LEFT / -RIGHT) and positive travel.
 * No auto-start, no fixed test route, no generated motor PWM from the planner. */
typedef enum {MOTION_IDLE=0,MOTION_READY=1,MOTION_RUNNING=2,
              MOTION_DONE=3,MOTION_ABORT=4,MOTION_HOLD=5,MOTION_RECOVERY=6} MotionState;
typedef enum {MOTION_NONE=0,MOTION_TURN=1,MOTION_FORWARD=2} MotionKind;
typedef enum {MOTION_OK=0,MOTION_REACHED=1,MOTION_SW2=2,MOTION_IR=3,
 MOTION_TOF=4,MOTION_GYRO=5,MOTION_TIMEOUT=6,MOTION_NO_PROGRESS=7,
 MOTION_LOOP=8,MOTION_MOTOR_REJECT=9,MOTION_BAD_REQUEST=10,
 MOTION_WRONG_DIRECTION=11,MOTION_HEADING=12,MOTION_STALL=13,
 MOTION_HOLD_TIMEOUT=14,MOTION_SETTLE_TIMEOUT=15,
 MOTION_SENSOR_LINK=16,MOTION_GYRO_QUALITY=17,MOTION_REPLAN_PAUSE=18,
 MOTION_REPLAN_FAILED=19,MOTION_RECOVERY_FAILED=20} MotionReason;
typedef struct {
 uint8_t state,kind,reason,armed,settled_samples;
 uint8_t path_active;
 uint8_t turn_stage; /* 0 primary, 1 settle, 2/3 bounded correction +/-, 4 final settle */
 uint32_t turn_stage_age;
 uint32_t since_ms,stop_ms,pi_ms,stall_ms,pi_updates;
 uint32_t completed,aborts;
 uint32_t sensor_pause_ms,sensor_pause_total_ms;
 uint8_t sensor_previous_state;
 uint32_t hold_since_ms,clear_since_ms,hold_total_ms,hold_count,resume_count;
 int32_t start_left,start_right,prev_left,prev_right,stall_left,stall_right;
 int32_t ticks_left,ticks_right;
 float start_heading,forward_heading,actual_deg,target_deg,travel_mm,target_mm;
 float measured_left_rpm,measured_right_rpm,target_left_rpm,target_right_rpm;
 float path_left_rpm,path_right_rpm;
 float speed_cap_rpm; /* zero = original cruise (normal route) */
 int16_t pwm_left,pwm_right,peak_left,peak_right;
 WheelSpeedPI pi_left,pi_right;
 MotionController forward_controller;
} MotionRuntime;
void MotionRuntime_Init(MotionRuntime *m);
void MotionRuntime_Arm(MotionRuntime *m);
void MotionRuntime_Emergency(MotionRuntime *m,uint32_t now);
/* Stops a segment without claiming it reached its target. Only the
 * dynamic supervisor may call this, followed by actual wheel settling. */
uint8_t MotionRuntime_PauseForReplan(MotionRuntime *m,uint32_t now,
                                    float heading_rad,int32_t left,int32_t right);
/* R15: a diagnosed sensor failure stops and preserves the progress snapshot. */
/* No new direction or motor start: extend only an already running forward
 * command; caller must verify the new corridor and fresh clearance. */
uint8_t MotionRuntime_ExtendForward(MotionRuntime *m,float cumulative_mm);
/* Terminal supervisor requests a stop only after the verified goal pose. */
uint8_t MotionRuntime_FinishAtGoal(MotionRuntime *m,uint32_t now,float heading_rad,int32_t left,int32_t right);
/* Pausing preserves command origin, target, progress and armed session.
 * Caller must independently confirm sensor health, standstill and clearance
 * before resuming. Update cannot drive PWM while in MOTION_RECOVERY. */
uint8_t MotionRuntime_PauseSensor(MotionRuntime *m,uint32_t now,float heading,int32_t left,int32_t right);
uint8_t MotionRuntime_ResumeSensor(MotionRuntime *m,uint32_t now,float heading,int32_t left,int32_t right);
void MotionRuntime_SensorFault(MotionRuntime *m,MotionReason reason,uint32_t now,
                               float heading_rad,int32_t left,int32_t right);
uint8_t MotionRuntime_BeginTurn(MotionRuntime *m,float degrees,uint32_t now,
                               float heading,int32_t left,int32_t right);
uint8_t MotionRuntime_BeginPath(MotionRuntime *m,float mm,uint32_t now,
                               float heading,int32_t left,int32_t right);
uint8_t MotionRuntime_BeginForward(MotionRuntime *m,float mm,uint32_t now,
                                  float heading,float target_heading,
                                  int32_t left,int32_t right);
void MotionRuntime_Update(MotionRuntime *m,uint32_t now,uint8_t sw2,uint8_t ir,
 uint8_t tof_link_ok,uint8_t navigation_decision,uint8_t verified_pivot,
 uint8_t gyro_ok,uint32_t gyro_age,
 float heading_rad,int32_t left,int32_t right,uint32_t loop_gap);
#endif
