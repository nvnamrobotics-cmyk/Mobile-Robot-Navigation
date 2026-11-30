#ifndef R162_DYNAMIC_H
#define R162_DYNAMIC_H
#include "robot_config.h"
#include "competition_arena.h"
#include "motion_runtime.h"
typedef enum { R162_IDLE=0,R162_OBSERVING,R162_HIT,R162_STOPPING,R162_PLAN_READY,
 R162_TURN_WAIT,R162_TURN_SETTLE,R162_FORWARD_READY,R162_FORWARD_WAIT,
 R162_FORWARD_SETTLE,R162_REACHED,R162_BLOCKED,R162_PREVIEW,R163_W2_SCAN,R162_PLANNING } R162State;
typedef enum { R162_OK=0,R162_BAD_POSE,R162_NO_PATH,R162_CAPACITY,R162_SENSOR,
 R162_UNSAFE,R162_TIMEOUT,R162_TRACKING,R162_SW2,R162_RUNTIME,R162_IR, R163_CAL_REQUIRED,R163_W2_MISMATCH,R163_FRONT_BLOCKED,R163_SIDE_BLOCKED,R163_STALE_TOF,R163_POSE_MAP,R165_EXIT_NO_LANE } R162Reason;
typedef struct {float x,y; uint8_t side;} R162Hit;
typedef struct {
 uint32_t now,gyro_age,stamp[3];
 float x,y,heading_deg,gyro_world_deg,gyro_rad;
 float gyro_consistency_deg; /* fused vs independent integrated gyro, after bounded-gap reference */
 int32_t left,right;
 uint16_t mm[3];
 uint8_t valid[3],sw2,ir,gyro_ok,nav;
} R162Input;
typedef struct {
 uint8_t initialized,execute,calibrated,state,reason,owns,hit_count,path_count,path_index;
 uint8_t plan_serial,replans;
 uint8_t anchored,zone,trigger,anchor_checked;
 uint8_t pivot_active,pivot_permit;
 uint32_t local_step_serial,rolling_extensions;
 uint16_t exit_blocked_mask;
 uint8_t exit_replans,flow; /* 0 inspect, 1 clear, 2 side advisory, 3 caution, 4 replan, 5 safe wait, 6 exit, 7 finish */
 float exit_goal_x;
 float local_target_x,local_target_y;
 float raw_x,raw_y,map_x,map_y,map_heading,scale,anchor_raw_x,anchor_raw_y,anchor_raw_heading;
 uint32_t max_update_ms;
 float plan_x,plan_y;
 uint8_t last_leg_index,last_leg_serial;
 float last_target_mm,last_actual_mm,last_pose_error,last_target_deg,last_actual_deg;
 int32_t last_left,last_right;
 R162Hit hits[4];
 ArenaCell path[ROBOT_R162_MAX_PATH];
} R162Snapshot;
extern R162Snapshot r162_snapshot;
void R162_Init(void);
/* Read-only arena transform. The continuous course establishes it at SW1. */
void R162_InvalidateRays(void);
void R162_RecoveryObserve(const R162Input *raw);
uint8_t R162_RecoveryTryReplan(const R162Input *raw,MotionRuntime *motion);
void R162_RecoveryAdvanceClocks(uint32_t elapsed);
uint8_t R162_RecoveryMotionClear(const R162Input *world,const MotionRuntime *m);
uint8_t R162_TransformAnchored(const R162Input *raw,R162Input *world);
uint8_t R162_ExitStagingPose(float x,float y);
uint8_t R162_ExitClear(float x,float y);
float R165_ExitTargetX(void);
uint8_t R165_SidesClear(const R162Input *i);
uint8_t R165_SideClear(const R162Input *i,uint8_t side);
uint8_t R165_AlternateExit(const R162Input *raw,MotionRuntime *m);
uint8_t R162_ReturnToStaging(const R162Input *raw,MotionRuntime *m);
/* Only for the active, verified in-place turn, never a forward command. */
#if !ROBOT_CONTINUOUS_COURSE
uint8_t R162_CanPivotWhileHeld(const R162Input *raw);
uint8_t R162_PivotFootprintSafe(const R162Input *raw);
#endif
/* Planner-only; no actuator output. All overlay state is removed afterwards. */
uint8_t R162_Plan(float x,float y);
/* Returns true when the fixed executor must not issue commands. */
uint8_t R162_Update(const R162Input *in, MotionRuntime *motion,
                    uint8_t (*turn)(float),uint8_t (*forward)(float,float));
#endif
