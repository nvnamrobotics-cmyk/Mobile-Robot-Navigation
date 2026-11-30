#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H
/* V5.3-ready BASELINE. Geometry and calibration from measured V4.3/V5.1 hardware. */
#include "continuous_course_config.h"
#define ROBOT_BODY_RADIUS_M 0.050f


#define ROBOT_WHEEL_RADIUS_M 0.017f


#define ROBOT_WHEEL_BASE_M 0.086f
/* Five wheel turns: 13925 left and 13855 right encoder counts. */
#define ROBOT_ENCODER_LEFT_CPR 2785.0f
#define ROBOT_ENCODER_RIGHT_CPR 2771.0f
#define ROBOT_ENCODER_COUNTS_PER_WHEEL_REV 2778.0f
#define ROBOT_MOTOR_LEFT_POLARITY 1
#define ROBOT_MOTOR_RIGHT_POLARITY 1
#define ROBOT_ENCODER_LEFT_POLARITY 1
#define ROBOT_ENCODER_RIGHT_POLARITY (-1)
#define ROBOT_GYRO_SIGN 1.0f
#define ROBOT_GYRO_SCALE 1.0f
#define ROBOT_GYRO_RESIDUAL_BIAS_RAD_S 0.0f
#define ROBOT_GYRO_FUSION_WEIGHT 0.80f
#define ROBOT_GYRO_MAX_AGE_MS 35U
#define ROBOT_ODOMETRY_PERIOD_MS 20U
/* 0U enables all three ToF sensors and the front ToF motion guards.
 * 1U is the fixed-route diagnostic mode with ToF disabled. */
#define ROBOT_D1_FIXED_ROUTE_NO_TOF 0U
#define ROBOT_TOF_POLL_PERIOD_MS 5U

#define ROBOT_TOF_STALE_TIMEOUT_MS 400U


#define ROBOT_TOF_MAX_VALID_MM 1500U
/* Measured positive range bias, one value per mounted ToF. */
#define ROBOT_TOF_LEFT_BIAS_MM 21U
#define ROBOT_TOF_FRONT_BIAS_MM 29U
#define ROBOT_TOF_RIGHT_BIAS_MM 18U


/* Tested polarity on this robot: PB14/PB15 GPIO HIGH = black boundary. */
#define ROBOT_IR_ACTIVE_LEVEL GPIO_PIN_SET
#define ROBOT_FRONT_STOP_MM 100U


#define ROBOT_V51_FRONT_HARD_STOP_MM 10U


#define ROBOT_V51_FRONT_RELEASE_MARGIN_MM 10U
#define ROBOT_V51_IR_CONFIRM_MS 55U
#define ROBOT_V51_IR_RELEASE_MS 100U
#define ROBOT_V51_TOF_PACKET_TIMEOUT_MS 450U
#define ROBOT_V51_CLEAR_CONFIRM_MS 2500U /* Last observed R14 config(3).csv. */


#define ROBOT_V51_HOLD_TIMEOUT_MS 10000U



/* Local avoidance is advisory; no direct PWM permissions. */
#define ROBOT_V52_SIDE_FRESH_MS 220U
#define ROBOT_V52_SIDE_CANDIDATE_MM 350U
#define ROBOT_V52_SIDE_TIE_MARGIN_MM 40U
#define ROBOT_V52_DECISION_CONFIRM_MS 200U
#define ROBOT_V52_TIE_PREFERENCE_LEFT 1U
#define ROBOT_V52B_SIDE_MARGIN_MM 50U
#define ROBOT_V52B_FRONT_MIN_TURN_MM 160U
#define ROBOT_V52B_READY_CONFIRM_MS 300U
/* Motion calibration: keep identical to physically successful V4.3.x / BM2.3. */
#define ROBOT_V42_TARGET_RPM 10.0f
#define ROBOT_V42_PWM_LIMIT_PERMILLE 400
#define ROBOT_V42_ENCODER_LPF_ALPHA 0.30f
#define ROBOT_V42_KP 5.0f
#define ROBOT_V42_KI 10.0f
#define ROBOT_V42_FF_PERMILLE 60.0f /* R15.2 initial estimate from 190/35 and 210/38 RPM. */
#define ROBOT_R152_START_BOOST_S 0.12f
#define ROBOT_R152_MOVING_RPM 2.0f
#define ROBOT_R152_OVERSPEED_RPM 3.0f

#define ROBOT_V43_CRUISE_RPM 24.0f


#define ROBOT_V43_DISTANCE_TOL_MM 3.0f
#define ROBOT_V43_HEADING_KP_RPM_RAD 9.0f
#define ROBOT_V43_HEADING_CORRECTION_MAX_RPM 1.5f
#define ROBOT_V431_APPROACH_MIN_RPM 8.0f /* R11 reduce low-speed stick-slip */
#define ROBOT_V431_APPROACH_DECEL_MM 25.0f/* R11 reduce crawling duration */


#define ROBOT_V431_PWM_FLOOR_PERMILLE 210


#define ROBOT_V431_MAX_FORWARD_HEADING_DEG 12.0f
#define ROBOT_V431_STALL_WINDOW_MS 750U
#define ROBOT_V431_STALL_MIN_TICKS 2U
#define ROBOT_V431_STALL_PWM_THRESHOLD 120U


#define ROBOT_V432_TURN_MIN_RPM 9.0f


#define ROBOT_V432_TURN_DECEL_RAD 0.35f
#define ROBOT_V432_TURN_PWM_FLOOR_PERMILLE 190
/* R16.7: independent tested-range turn profile; tune after physical measurement. */
#define ROBOT_R167_TURN_RPM 25.0f
#define ROBOT_R167_TURN_RAMP_RPM_S 24.0f
#define ROBOT_R167_TURN_TOL_DEG 1.0f
#define ROBOT_R167_TURN_BRAKE_DEG 0.8f
#define ROBOT_R167_CORRECT_MAX_DEG 4.0f
#define ROBOT_R167_CORRECT_RPM 7.0f
#define ROBOT_R167_CORRECT_TIMEOUT_MS 700U
#define ROBOT_R167_SIDE_NEAR_MM 60U
#define ROBOT_R167_SIDE_CAUTION_RPM 12.0f
/* One motor owner, fail-closed until V5.3 route/footprint validation is integrated.
 * No legacy test PWM path or test-only ToF bypass exists in this project. */
/* Fixed 8-segment route; motor output requires an accepted SW1 start. */
#define ROBOT_MOTION_OUTPUT_ENABLE 1U
/* V5.3-C1: create waypoint turn+forward preview at boot, motor OFF.
 * Future physical execution requires THREE intentional changes: executor gate,
 * PWM gate, and explicit start alignment confirmation. Do not change in C1. */
#define ROBOT_V53C1_PREVIEW_ENABLE 1U
#define ROBOT_V53C1_EXECUTE_ENABLE 1U
#define ROBOT_V53C1_START_ALIGNMENT_CONFIRMED 1U
/* V5.3-D1 physical integration: 8 segment diagnostic on verified FIXED arena.
 * Default keeps PWM and execution LOCKED. When explicitly armed with THREE
 * C1 safety gates after physically aligning the robot center, SW1 starts
 * a one-shot first-leg run (RIGHT ~26.57 deg, forward ~223.6 mm). On pass
 * route latches LIMIT_REACHED and never starts segment 2. No auto-repeat.
 * The original 8-segment route remains available for subsequent acceptance.
 */
#ifndef ROBOT_V53D1_MAX_SEGMENTS
#define ROBOT_V53D1_MAX_SEGMENTS 8U
#endif
#if ROBOT_V53D1_MAX_SEGMENTS < 1U || ROBOT_V53D1_MAX_SEGMENTS > 8U
#error "D1 segment limit must be in [1..8]"
#endif
#define ROBOT_V53D1_START_X_MM 300
#define ROBOT_V53D1_START_Y_MM (-50)
#define ROBOT_V53D1_START_HEADING_DEG 90
/* Actual placement (300,-50); line y=0. The planner still starts at the interior cell. */
#ifndef ROBOT_R164_ENTRY_ENABLE
#define ROBOT_R164_ENTRY_ENABLE 1U
#endif
#include "r164_entry_config.h"
#ifndef ROBOT_R164_ENTRY_ENCODER_MM
#define ROBOT_R164_ENTRY_ENCODER_MM 125.0f
#endif
#define ROBOT_R164_ENTRY_X_MM 300.0f
#define ROBOT_R164_ENTRY_Y_MM 75.0f
#if ROBOT_CONTINUOUS_COURSE
#define ROBOT_R164_EXIT_X_MM 1325.0f
#else
#define ROBOT_R164_EXIT_X_MM 1625.0f
#endif
#define ROBOT_R164_EXIT_CHECK_Y_MM (-75.0f)
#define ROBOT_R164_EXIT_Y_MM (ROBOT_R164_EXIT_CHECK_Y_MM-(ROBOT_CONTINUOUS_COURSE?100.0f:0.0f))
#define ROBOT_R164_EXIT_MIN_Y_MM (ROBOT_R164_EXIT_Y_MM-25.0f)
#define ROBOT_R164_EXIT_IR_MIN_Y_MM (ROBOT_CONTINUOUS_COURSE?-100.0f:-ROBOT_R164_LINE_WINDOW_MM)
#define ROBOT_R164_GATE_RPM 12.0f
#define ROBOT_R164_LOCAL_STEP_MM 180.0f
/* Rolling local window: extend an existing straight command only on new
 * fresh rays and a verified clear corridor. Do not change stop thresholds. */
#define ROBOT_R165_EXTEND_MIN_MM 30.0f
#define ROBOT_R165_MAX_EXIT_REPLANS 2U
#define ROBOT_R165_FINISH_Y_MM (ROBOT_R164_EXIT_Y_MM+10.0f)
#define ROBOT_R164_LOCAL_EXTRA_MM 20.0f
#define ROBOT_R164_GATE_X_TOL_MM 25.0f
#define ROBOT_R164_GATE_HEADING_TOL_DEG 7.0f
/* A* handoff window and minimum center-to-box clearance at T16. */
#define ROBOT_R164_GATE_STAGE_MAX_Y_MM 95.0f
#define ROBOT_R164_GATE_T16_CLEARANCE_MM 70.0f
#define ROBOT_R164_LINE_WINDOW_MM 65.0f
/* V5.3-C0: build fixed-only route once for Live Expressions; no motor PWM. */
#define ROBOT_V53C_FIXED_PREVIEW_ENABLE 1U
#define ROBOT_MOTION_PWM_LIMIT_PERMILLE ROBOT_V42_PWM_LIMIT_PERMILLE
#define ROBOT_MOTION_PERIOD_MS 20U


#define ROBOT_MOTION_RPM_RAMP_PER_S 18.0f


#define ROBOT_MOTION_CAUTION_RPM 6.0f
#define ROBOT_MOTION_SETTLE_MAX_RPM 2.0f
#define ROBOT_MOTION_SETTLE_SAMPLES 2U
#define ROBOT_MOTION_SETTLE_TIMEOUT_MS 600U
#define ROBOT_MOTION_MAX_LOOP_GAP_MS 150U
/* D1: retry a transient dispatch rejection while PWM is OFF; fail closed on timeout. */
#define ROBOT_V53C1_DISPATCH_RETRY_MS 1500U
/* Pre-control refresh is NOT an age-limit increase.  A real MPU sample
 * must succeed before a command can pass the unchanged 55 ms safety gate. */
#define ROBOT_D1_GYRO_REFRESH_TRIGGER_MS 20U
#define ROBOT_MOTION_MAX_GYRO_AGE_MS 100U
/* Accumulated separation of fused yaw and independently integrated gyro yaw. */
#define ROBOT_POSE_GYRO_CONSISTENCY_MAX_DEG (ROBOT_CONTINUOUS_COURSE?12.0f:8.0f)
/* R15.0/1: bounded recovery at rest and independent gyro quality checks.
 * A missing integration interval while moving still invalidates heading. */
/* R16.6: bounded stationary mission recovery; no stale gyro authorizes PWM.
 * Initial tuning values, not measurements. Keep original freshness guards. */
#define ROBOT_R166_IMU_TIMEOUT_MS 6U
#define ROBOT_R166_PAUSE_TIMEOUT_MS 18000U
/* No cumulative limit on successfully recovered interruptions.
 * Every episode retains its original 18 s timeout, wheel drift and fresh
 * sensor/pose guards. Persistent bus failure never authorizes motion. */
#define ROBOT_R1661_FAST_SAMPLES 20U
#define ROBOT_R1661_FAST_SAMPLE_TIMEOUT_MS 700U
#define ROBOT_R1661_FAST_BIAS_CHANGE_DPS 1.0f
#define ROBOT_R1661_POSE_START_TOL_MM 30.0f
#define ROBOT_R1661_POSE_DISTANCE_DELTA_MM 25.0f
#define ROBOT_R1661_POSE_HEADING_DELTA_DEG 6.0f
#define ROBOT_R166_MAX_WHEEL_DRIFT_MM 15.0f
#define ROBOT_R166_MAX_YAW_DRIFT_DEG 3.0f
#define ROBOT_R166_RESUME_CLEAR_MS 300U
/* Scalar incremental yaw Kalman (rad^2 per 20 ms, initial tuning). */
#define ROBOT_R166_KALMAN_Q 0.00030f
#define ROBOT_R166_KALMAN_R 0.000075f
#define ROBOT_R15_RECOVERY_ATTEMPTS 3U
#define ROBOT_R15_RECOVERY_BACKOFF_MS 1000U
#define ROBOT_R15_STILL_MS 300U
#define ROBOT_R15_STILL_TIMEOUT_MS 5000U
#define ROBOT_R15_STILL_TICKS 8
#define ROBOT_R15_CAL_SAMPLES 120U
#define ROBOT_R15_CAL_TIMEOUT_MS 3000U
#define ROBOT_R15_CAL_MAX_BIAS_DPS 20.0f
#define ROBOT_R15_CAL_MAX_STD_DPS 1.5f
#define ROBOT_R15_CAL_MAX_SPAN_DPS 8.0f
#define ROBOT_R15_VERIFY_MS 300U
#define ROBOT_R15_VERIFY_TIMEOUT_MS 4000U
#define ROBOT_R15_GYRO_FROZEN_ENCODER_DEG 8.0f
#define ROBOT_R15_GYRO_FROZEN_DELTA_DEG 1.5f
#define ROBOT_R15_GYRO_DISAGREE_DEG 8.0f
#define ROBOT_R15_GYRO_DISAGREE_HARD_DEG 14.0f
#define ROBOT_R15_GYRO_DISAGREE_CONFIRM_MS 150U
#define ROBOT_R15_GYRO_IDLE_DRIFT_DEG 3.0f
#define ROBOT_R15_GYRO_IDLE_WINDOW_MS 1000U
#define ROBOT_R15_GYRO_INTEGRATION_GAP_MS 40U


#define ROBOT_MOTION_TURN_TIMEOUT_MS 6000U
#define ROBOT_MOTION_FORWARD_TIMEOUT_MS 90000U


#define ROBOT_MOTION_NO_TURN_MS 700U
#define ROBOT_MOTION_TURN_MIN_DEG 3.0f
#define ROBOT_MOTION_TURN_MAX_DEG 180.0f
#define ROBOT_MOTION_FORWARD_MAX_MM 1200.0f
/* R9: optional telemetry via UART1 PA9 -> HC05 RXD, 115200 8N1. */
#define ROBOT_R9_HC05_TELEMETRY 0U /* R10: Bluetooth TX disabled */
#define ROBOT_R9_HC05_PERIOD_MS 200U
/* R9 experimental forward approach (can revert to R8 via 0U). */
#define ROBOT_R9_FORWARD_SMOOTH 0U /* R10: return to R8 forward control */
#define ROBOT_R9_APPROACH_DECEL_MM 55.0f
#define ROBOT_R9_APPROACH_MIN_RPM 8.0f
#define ROBOT_R9_FORWARD_PWM_SLEW_PER_UPDATE 25
#define ROBOT_VERBOSE_UART 0
/* R14 one-way telemetry on USART1 (PA9 TX -> module RXD).
 * 0 disables the transmitter without changing motion behaviour. */
#define ROBOT_R14_BT_TELEMETRY 1U
#define ROBOT_R14_BT_BAUD 38400U
#define ROBOT_R14_BT_PERIOD_MS 200U
#define ROBOT_R14_BT_EVENT_MIN_MS 150U
#define ROBOT_R14_BT_REPLAY_MS 2000U
#define ROBOT_R14_BT_TX_TIMEOUT_MS 200U
/* R16.3: active planner is selected automatically by a measured profile.
 * Unconfigured units retain the successful fixed route and collect calibration logs. */
#include "r163_calibration.h"
#if R163_PROFILE_VERIFIED && !defined(R163_MEASURED_PROFILE_VERSION)
#error "Generate measured R16.7 calibration using PC_BLE/calibrate_r163.py; do not edit only VERIFIED"
#endif
#if ROBOT_CONTINUOUS_COURSE
#define ROBOT_R162_EXECUTE_REPLAN ROBOT_COURSE_ASTAR
#define ROBOT_R162_MOUNTS_CONFIRMED 0U
#define ROBOT_R162_POSE_CONFIRMED 0U
#if ROBOT_D1_FIXED_ROUTE_NO_TOF
#error "The continuous course requires ToF safety"
#endif
#define ROBOT_R162_LEFT_FORWARD_MM ROBOT_COURSE_LEFT_FORWARD_MM
#define ROBOT_R162_LEFT_LEFT_MM ROBOT_COURSE_LEFT_LEFT_MM
#define ROBOT_R162_LEFT_ANGLE_DEG ROBOT_COURSE_LEFT_ANGLE_DEG
#define ROBOT_R162_FRONT_FORWARD_MM ROBOT_COURSE_FRONT_FORWARD_MM
#define ROBOT_R162_FRONT_LEFT_MM ROBOT_COURSE_FRONT_LEFT_MM
#define ROBOT_R162_FRONT_ANGLE_DEG ROBOT_COURSE_FRONT_ANGLE_DEG
#define ROBOT_R162_RIGHT_FORWARD_MM ROBOT_COURSE_RIGHT_FORWARD_MM
#define ROBOT_R162_RIGHT_LEFT_MM ROBOT_COURSE_RIGHT_LEFT_MM
#define ROBOT_R162_RIGHT_ANGLE_DEG ROBOT_COURSE_RIGHT_ANGLE_DEG
#else
#ifndef ROBOT_R162_EXECUTE_REPLAN
#define ROBOT_R162_EXECUTE_REPLAN R163_PROFILE_VERIFIED
#endif
#ifndef ROBOT_R162_MOUNTS_CONFIRMED
#define ROBOT_R162_MOUNTS_CONFIRMED R163_PROFILE_VERIFIED
#endif
#ifndef ROBOT_R162_POSE_CONFIRMED
#define ROBOT_R162_POSE_CONFIRMED R163_PROFILE_VERIFIED
#endif
#if defined(STM32F103xB) && ROBOT_R162_EXECUTE_REPLAN && !R163_PROFILE_VERIFIED
#error "Real STM32 detour execution requires a generated measured profile"
#endif
#if ROBOT_R162_EXECUTE_REPLAN && (!ROBOT_R162_MOUNTS_CONFIRMED || !ROBOT_R162_POSE_CONFIRMED || ROBOT_D1_FIXED_ROUTE_NO_TOF)
#error "Dynamic execution requires measured ToF geometry, verified arena pose and all ToF guards"
#endif
/* Millimetres relative to the robot center: forward, left; angles CCW.
 * These defaults are nominal and NOT measured. */
#define ROBOT_R162_LEFT_FORWARD_MM R163_LEFT_FORWARD_MM
#define ROBOT_R162_LEFT_LEFT_MM R163_LEFT_LEFT_MM
#define ROBOT_R162_LEFT_ANGLE_DEG R163_LEFT_ANGLE_DEG
#define ROBOT_R162_FRONT_FORWARD_MM R163_FRONT_FORWARD_MM
#define ROBOT_R162_FRONT_LEFT_MM R163_FRONT_LEFT_MM
#define ROBOT_R162_FRONT_ANGLE_DEG R163_FRONT_ANGLE_DEG
#define ROBOT_R162_RIGHT_FORWARD_MM R163_RIGHT_FORWARD_MM
#define ROBOT_R162_RIGHT_LEFT_MM R163_RIGHT_LEFT_MM
#define ROBOT_R162_RIGHT_ANGLE_DEG R163_RIGHT_ANGLE_DEG
#endif
#define ROBOT_R162_LOOKAHEAD_MM 350U
#define ROBOT_R162_NEW_HIT_MAX_MM 200U /* Calibrated range from the ToF optical center. */
#define ROBOT_R162_EDGE_VIEW_DEG 15.0f
#define ROBOT_R162_EDGE_MATCH_MM 100.0f
#define ROBOT_R162_EDGE_MEMORY_MS 4000U
#define ROBOT_R162_FRESH_MS 100U
#define ROBOT_R162_CONFIRM_SAMPLES 3U
#define ROBOT_R162_CONFIRM_GAP_MS 300U
#define ROBOT_R162_HIT_AGREE_MM 50.0f
#define ROBOT_R162_STATIC_MATCH_MM 60.0f
/* Model the observed point as a 150 mm square before footprint inflation. */
#define ROBOT_R162_HIT_EXTENT_MM 75.0f
#define ROBOT_R162_POSE_MARGIN_MM 20.0f
#define ROBOT_R162_MAX_REPLANS 3U
#define ROBOT_R162_REPLAN_RPM 12.0f
#define ROBOT_R162_PIVOT_RESUME_MS 300U
#define ROBOT_R162_FIXED_EXTRA_MM 9.0f
#define ROBOT_R162_T14_NW_MARGIN_MM 30.0f
/* Center-to-obstacle clearance near the A* exit corridor (T15 and T17). */
#define ROBOT_R162_EXIT_PLAN_CLEARANCE_MM 85.0f
#define ROBOT_R162_EXIT_RUN_CLEARANCE_MM 70.0f
#define ROBOT_R162_FAST_PREFIX_MM 100U /* Extra front clearance before cruising. */
#define ROBOT_R162_MAX_PATH 16U
#define ROBOT_R162_STILL_MS 300U
#define ROBOT_R162_MIN_SIDE_MM 20U /* only in calibrated detour; nominal side clearance 25 mm */
#define ROBOT_R162_WAYPOINT_TOL_MM 15.0f
#define ROBOT_R162_MAX_LEG_MM 600.0f
#define ROBOT_R162_DIAG_PERIOD_MS 500U
#define ROBOT_R163_CAUTION_RPM 12.0f
#define ROBOT_R163_W2_REPEAT_TOL_MM 15.0f
#define ROBOT_R163_W2_REPEAT_TOL_DEG 5.0f
#define ROBOT_R163_PATH_MAX_START_OFFSET_MM 75.0f
#if ROBOT_V53C1_EXECUTE_ENABLE == 1U && (ROBOT_MOTION_OUTPUT_ENABLE != 1U || ROBOT_V53C1_START_ALIGNMENT_CONFIRMED != 1U)
#error "C1 route execution requires BOTH motor output and physical start alignment approval"
#endif
#if ROBOT_MOTION_OUTPUT_ENABLE != 0U && ROBOT_MOTION_OUTPUT_ENABLE != 1U
#error "ROBOT_MOTION_OUTPUT_ENABLE must be 0 or 1"
#endif
#if ROBOT_MOTION_PWM_LIMIT_PERMILLE != 400
#error "Motion PWM cap must equal 400 permille (R16.6 diagnostic profile)"
#endif
#endif
