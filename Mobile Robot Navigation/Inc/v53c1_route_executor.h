#ifndef V53C1_ROUTE_EXECUTOR_H
#define V53C1_ROUTE_EXECUTOR_H
#include <stdint.h>
#include "motion_runtime.h"
/* V5.3-C1: planned waypoint -> SIGNED physical turn + forward distance.
 * The 17-fixed-obstacle path is a STAGING route only, not finish crossing.
 * Heading convention: +degrees = CCW / LEFT; -degrees = CW / RIGHT.
 * The planner grid uses downward-positive Y; this adapter converts to
 * bottom-left millimeter coordinates before calculating atan2f.
 * No motor movement is authorized by merely producing this preview. */
#define V53C1_MAX_SEGMENTS 16U
#define V53C1_PROFILE_ID 0x530C1001UL
#define V53C1_START_HEADING_DEG 90.0f
typedef enum { V53C1_UNBUILT=0,V53C1_READY=1,V53C1_RUNNING=2,
  V53C1_STAGING_REACHED=3,V53C1_ABORT=4,V53C1_STALE=5,
  V53C1_LIMIT_REACHED=6,V53C1_EXITING=7,V53C1_FINISH_REACHED=8 } V53C1State;
typedef enum { V53C1_OK=0,V53C1_BAD_ROUTE=1,V53C1_ROUTE_CHANGED=2,
  V53C1_REQUEST_REJECTED=3,V53C1_MOTION_ABORT=4,V53C1_SW2=5,
  V53C1_SENSOR=6,V53C1_TOO_MANY_SEGMENTS=7,V53C1_NOT_SETTLED=8,
  V53C1_FRONT_WAIT_TIMEOUT=9,V53C1_DYNAMIC_STOP=10,V53C1_EXIT_CAL_REQUIRED=11,V53C1_EXIT_POSE=12,V53C1_EXIT_UNSAFE=13,V53C1_ENTRY_POSE=14,V53C1_EXIT_BLOCKED=15,V1661_POSE_PATH_UNSAFE=16 } V53C1Reason;
enum {C1_ENTRY_DISPATCH=7,C1_ENTRY_WAIT=8,C1_ENTRY_SETTLE=9,
 C1_EXIT_TURN_DISPATCH=10,C1_EXIT_TURN_WAIT=11,C1_EXIT_TURN_SETTLE=12,
 C1_EXIT_FORWARD_DISPATCH=13,C1_EXIT_FORWARD_WAIT=14,C1_EXIT_SETTLE=15};
typedef enum {V53C1_SEG_UNPLANNED=0,V53C1_SEG_PREVIEW=1,
  V53C1_SEG_EXECUTING=2,V53C1_SEG_PASS=3,V53C1_SEG_ABORT=4} V53C1SegmentState;
typedef struct {
 volatile uint32_t profile_id,map_revision;
 volatile uint8_t build_attempted,state,reason,route_valid;
 volatile uint8_t segment_count,command_count,turn_count,completed_segments;
 volatile uint8_t current_segment,phase,dispatch_count,stop_count;
 volatile uint16_t dispatch_retry_count; /* rejected calls before eventual accept */
 volatile float initial_heading_deg;
 volatile float target_heading_deg[V53C1_MAX_SEGMENTS];
 volatile float target_turn_deg[V53C1_MAX_SEGMENTS];
 volatile float target_distance_mm[V53C1_MAX_SEGMENTS];
 volatile float commanded_turn_deg[V53C1_MAX_SEGMENTS];
 volatile float actual_turn_deg[V53C1_MAX_SEGMENTS];
 volatile float actual_distance_mm[V53C1_MAX_SEGMENTS];
 volatile int32_t encoder_left[V53C1_MAX_SEGMENTS];
 volatile int32_t encoder_right[V53C1_MAX_SEGMENTS];
 volatile int16_t peak_pwm_left[V53C1_MAX_SEGMENTS];
 volatile int16_t peak_pwm_right[V53C1_MAX_SEGMENTS];
 volatile uint32_t segment_duration_ms[V53C1_MAX_SEGMENTS];
 /* R8 route timer; remains in RAM until MCU is reset. */
 volatile uint32_t run_start_ms,run_stop_ms,run_elapsed_ms;
 volatile uint32_t pose_corrected_mask;
 volatile float pose_delta_mm,pose_delta_deg;
 volatile uint32_t segment_started_ms[V53C1_MAX_SEGMENTS];
 volatile uint8_t last_completed_waypoint; /* 0=start, 1..8 waypoint reached */
 volatile uint8_t failed_segment_one_based; /* 0 if no failure */
 volatile uint8_t failure_motion_kind,failure_motion_reason;
 volatile float failure_travel_mm,failure_turn_deg;
 volatile uint8_t segment_status[V53C1_MAX_SEGMENTS];
 volatile uint8_t segment_reason[V53C1_MAX_SEGMENTS];
} V53C1Snapshot;
extern V53C1Snapshot v53c1_snapshot;
void V53C1_PreviewBuild(void);
/* This path is disabled by TWO compile-time guards in robot_config.h.
 * Only V5.3-D will approve real start alignment and motor authorization. */
uint8_t V53C1_Start(uint32_t now,float gyro_heading_rad);
/* 0 no correction, 1 accepted, 2 estimated original corridor unsafe. */
uint8_t V53C1_PreparePose(const MotionRuntime *m,float x,float y,float map_heading_offset,float physical_per_encoder);
void V53C1_RecoveryAdvanceClocks(uint32_t elapsed);
void V53C1_RecoveryAbort(uint32_t now,MotionRuntime *m,uint8_t reason);
void V53C1_Update(uint32_t now,MotionRuntime *motion,uint8_t sw2,uint8_t ir,
 uint8_t gyro_ok,uint8_t front_valid,uint8_t nav_decision,float gyro_heading_rad,
 uint8_t (*request_turn)(float),uint8_t (*request_forward)(float,float),
 void (*emergency_stop)(void));
#endif
