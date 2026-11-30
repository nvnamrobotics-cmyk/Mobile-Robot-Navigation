#include "r14_telemetry.h"
#include "r14_uart_dma.h"
#include "robot_config.h"
#include "robot_app.h"
#include "sensor_fusion.h"
#include "v53c1_route_executor.h"
#include "v53c_fixed_course.h"
#include "d1_start_latch.h"
#include "r162_dynamic.h"
#include "continuous_course.h"
#include <string.h>
#include <stddef.h>

#if ROBOT_R14_BT_TELEMETRY == 1U
extern volatile uint32_t r11_reset_csr_at_boot;

enum { FRAME_LIVE=1, FRAME_WAYPOINT=2, FRAME_CONFIG=3, FRAME_DYNAMIC=4 };
enum { HEADER_BYTES=12, CRC_BYTES=2, BUFFER_BYTES=584 };
enum { LIVE_WORDS=142, WAYPOINT_WORDS=25, CONFIG_WORDS=38, DYNAMIC_WORDS=78 };
_Static_assert(sizeof(float)==4,"Protocol uses IEEE754 binary32");
_Static_assert(HEADER_BYTES+LIVE_WORDS*4+CRC_BYTES<=BUFFER_BYTES,"Live frame too large");
_Static_assert(HEADER_BYTES+WAYPOINT_WORDS*4+CRC_BYTES<=BUFFER_BYTES,"Waypoint frame too large");
_Static_assert(HEADER_BYTES+CONFIG_WORDS*4+CRC_BYTES<=BUFFER_BYTES,"Config frame too large");

/* All word writes begin at 4-byte-aligned offsets; CRC is appended as
 * bytes. On little-endian STM32 the object representation is RBT5 wire
 * order. The uint8_t view may legally alias the aligned word storage. */
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "RBT5 word storage requires a little-endian target"
#endif
_Static_assert(BUFFER_BYTES%4U==0U,"Aligned frame buffer size");
static uint32_t frame_words[BUFFER_BYTES/4U];
#define frame ((uint8_t*)frame_words)
static uint16_t used;
static uint32_t sequence,last_live_ms,last_signature,last_config_ms,last_replay_ms;
static uint32_t last_dyn_ms,last_dyn_sig;
static uint8_t sent_config,captured,reported,replay_index;
static uint8_t raw_status[3];
static uint16_t raw_mm[3];
static uint32_t seen_hold_count;

typedef struct {
    uint32_t time_ms,segment,phase,valid,range,mm,age_ms;
} HoldRecord;
static HoldRecord hold;

typedef struct {
    uint32_t time_ms,hold_count,resume_count;
    float x_m,y_m,heading_rad;
} WaypointRecord;
static WaypointRecord records[V53C1_MAX_SEGMENTS];

static void put_word(uint32_t value)
{
    frame_words[used/4U]=value;
    used+=4U;
}

static void put_float(float value)
{
    uint32_t bits;
    memcpy(&bits,&value,sizeof(bits));
    put_word(bits);
}

/* Compact field tables for foreground telemetry. Each entry describes the
 * exact declared, aligned member type and offset; no change to RBT5 payload.
 * Do not use these for ISR-owned changing fields. */
typedef uint32_t WireWord __attribute__((may_alias));
enum { F_U8, F_U16, F_I16, F_WORD };
#define FIELD_TYPE(T,m) _Generic(((T*)0)->m, uint8_t:F_U8,uint16_t:F_U16,int16_t:F_I16,uint32_t:F_WORD,int32_t:F_WORD,float:F_WORD)
#define FIELD(T,m) ((uint16_t)(offsetof(T,m)|(FIELD_TYPE(T,m)<<13)))
#define NFIELDS(a) ((uint16_t)(sizeof(a)/sizeof((a)[0])))
_Static_assert(sizeof(RobotTelemetry)<8192 && sizeof(V53C1Snapshot)<8192,"field offset");
static __attribute__((noinline)) void put_fields_i(const volatile void *object,const uint16_t *fields,uint16_t n,uint8_t i)
{
    const volatile unsigned char *base=object;
    while(n--){
        uint16_t v=*fields++;
        const volatile void *p=base+(v&8191U);
        switch(v>>13){
        case F_U8: put_word(((const volatile uint8_t*)p)[i]);break;
        case F_U16:put_word(((const volatile uint16_t*)p)[i]);break;
        case F_I16:put_word((uint32_t)((const volatile int16_t*)p)[i]);break;
        case F_WORD:put_word(((const volatile WireWord*)p)[i]);break;
        }
    }
}

#define put_fields(o,f,n) put_fields_i(o,f,n,0U)

static uint16_t crc16(const uint8_t *data,uint16_t length)
{
    /* CRC-16/CCITT-FALSE; matches Python binascii.crc_hqx(data, 0xffff). */
    uint16_t crc=0xffffU;
    for(uint16_t i=0;i<length;i++){
        crc^=(uint16_t)data[i]<<8;
        for(uint8_t bit=0;bit<8U;bit++)
            crc=(uint16_t)((crc<<1)^((crc&0x8000U)?0x1021U:0U));
    }
    return crc;
}

static void begin_frame(uint8_t type,uint16_t words)
{
    const uint16_t payload_bytes=words*4U;
    frame[0]='R'; frame[1]='B'; frame[2]='T'; frame[3]='5';
    frame[4]=1U; frame[5]=type;
    frame[6]=(uint8_t)payload_bytes; frame[7]=(uint8_t)(payload_bytes>>8);
    used=8U;
    put_word(sequence++);
}

static void send_frame(uint32_t now,uint16_t words)
{
    if(used!=HEADER_BYTES+words*4U)return;
    const uint16_t crc=crc16(frame,used);
    frame[used++]=(uint8_t)crc;
    frame[used++]=(uint8_t)(crc>>8);
    R14UartTx_Start(frame,used,now);
}

static void send_live(uint32_t now,uint32_t gyro_age_ms)
{
    const RobotTelemetry *t=&robot_telemetry;
    const V53C1Snapshot *s=&v53c1_snapshot;
    const uint8_t i=s->current_segment<V53C1_MAX_SEGMENTS?s->current_segment:0U;
    begin_frame(FRAME_LIVE,LIVE_WORDS);
    put_word((uint32_t)(now)); /* time_ms */
    static const uint16_t fields_1[]={
        FIELD(V53C1Snapshot,run_start_ms), /* run_start_ms */
        FIELD(V53C1Snapshot,run_elapsed_ms), /* run_elapsed_ms */
        FIELD(V53C1Snapshot,state), /* route_state */
        FIELD(V53C1Snapshot,reason), /* route_reason */
        FIELD(V53C1Snapshot,phase), /* phase */
        FIELD(V53C1Snapshot,current_segment), /* segment */
        FIELD(V53C1Snapshot,last_completed_waypoint), /* last_wp */
        FIELD(V53C1Snapshot,segment_count), /* segments */
    };
    put_fields(s,fields_1,NFIELDS(fields_1));
    put_word((uint32_t)(ROBOT_CONTINUOUS_COURSE?ROBOT_COURSE_SEGMENTS:ROBOT_V53D1_MAX_SEGMENTS)); /* max_segments */
    put_word((uint32_t)(s->route_valid)); /* route_valid */
    static const uint16_t fields_2[]={
        FIELD(RobotTelemetry,motion_state), /* motion_state */
        FIELD(RobotTelemetry,motion_kind), /* motion_kind */
        FIELD(RobotTelemetry,motion_reason), /* motion_reason */
    };
    put_fields(t,fields_2,NFIELDS(fields_2));
    static const uint16_t fields_3[]={
        FIELD(V53C1Snapshot,failed_segment_one_based), /* failed_segment */
        FIELD(V53C1Snapshot,failure_motion_kind), /* failure_kind */
        FIELD(V53C1Snapshot,failure_motion_reason), /* failure_reason */
    };
    put_fields(s,fields_3,NFIELDS(fields_3));
    static const uint16_t fields_4[]={
        FIELD(RobotTelemetry,nav_state), /* nav_state */
        FIELD(RobotTelemetry,fault), /* fault */
        FIELD(RobotTelemetry,sw1_pressed), /* sw1 */
        FIELD(RobotTelemetry,sw2_pressed), /* sw2 */
    };
    put_fields(t,fields_4,NFIELDS(fields_4));
    put_word((uint32_t)(t->nav_ir_confirmed[0] | (t->nav_ir_confirmed[1]<<1U))); /* ir_mask */
    put_word((uint32_t)(t->mpu_online)); /* mpu_online */
    put_word((uint32_t)(d1_start_snapshot.state)); /* start_state */
    put_word((uint32_t)(d1_start_snapshot.last_block_mask)); /* start_block */
    put_word((uint32_t)(d1_start_snapshot.block_seen_mask)); /* start_seen */
    static const uint16_t fields_5[]={
        FIELD(RobotTelemetry,motion_request_last_reject), /* request_reject */
        FIELD(RobotTelemetry,motion_request_reject_count), /* request_reject_count */
    };
    put_fields(t,fields_5,NFIELDS(fields_5));
    put_word((uint32_t)(s->dispatch_retry_count)); /* dispatch_retry_count */
    static const uint16_t fields_6[]={
        FIELD(RobotTelemetry,motion_hold_count), /* hold_count */
        FIELD(RobotTelemetry,motion_resume_count), /* resume_count */
        FIELD(RobotTelemetry,motion_hold_ms), /* hold_ms */
    };
    put_fields(t,fields_6,NFIELDS(fields_6));
    put_word((uint32_t)(hold.time_ms)); /* last_hold_time_ms */
    put_word((uint32_t)(hold.segment)); /* last_hold_segment */
    put_word((uint32_t)(hold.phase)); /* last_hold_phase */
    put_word((uint32_t)(hold.valid)); /* last_hold_valid */
    put_word((uint32_t)(hold.range)); /* last_hold_range */
    put_word((uint32_t)(hold.mm)); /* last_hold_mm */
    put_word((uint32_t)(hold.age_ms)); /* last_hold_age_ms */
    put_word((uint32_t)(gyro_age_ms)); /* gyro_age_ms */
    static const uint16_t fields_7[]={
        FIELD(RobotTelemetry,motion_control_gap_last_ms), /* control_gap_ms */
        FIELD(RobotTelemetry,motion_control_gap_max_active_ms), /* control_gap_max_ms */
        FIELD(RobotTelemetry,motion_gyro_age_max_active_ms), /* gyro_age_max_ms */
        FIELD(RobotTelemetry,tof_max_block_ms), /* tof_max_block_ms */
    };
    put_fields(t,fields_7,NFIELDS(fields_7));
    put_word((uint32_t)(r11_reset_csr_at_boot)); /* reset_csr */
    put_word((uint32_t)(R14UartTx_Failures())); /* dma_errors */
    put_float((s->target_distance_mm[i])); /* planned_mm */
    put_float((s->target_heading_deg[i])); /* planned_heading_deg */
    put_float((s->target_turn_deg[i])); /* planned_turn_deg */
    static const uint16_t fields_8[]={
        FIELD(RobotTelemetry,motion_target_mm), /* target_mm */
        FIELD(RobotTelemetry,motion_actual_mm), /* actual_mm */
        FIELD(RobotTelemetry,motion_target_deg), /* target_deg */
        FIELD(RobotTelemetry,motion_actual_deg), /* actual_deg */
    };
    put_fields(t,fields_8,NFIELDS(fields_8));
    static const uint16_t fields_9[]={
        FIELD(V53C1Snapshot,failure_travel_mm), /* failure_mm */
        FIELD(V53C1Snapshot,failure_turn_deg), /* failure_deg */
    };
    put_fields(s,fields_9,NFIELDS(fields_9));
    static const uint16_t fields_10[]={
        FIELD(RobotTelemetry,left_ticks), /* left_ticks */
        FIELD(RobotTelemetry,right_ticks), /* right_ticks */
        FIELD(RobotTelemetry,motion_left_ticks), /* leg_left_ticks */
        FIELD(RobotTelemetry,motion_right_ticks), /* leg_right_ticks */
        FIELD(RobotTelemetry,motion_target_rpm_left), /* left_target_rpm */
        FIELD(RobotTelemetry,motion_target_rpm_right), /* right_target_rpm */
        FIELD(RobotTelemetry,motion_actual_rpm_left), /* left_rpm */
        FIELD(RobotTelemetry,motion_actual_rpm_right), /* right_rpm */
        FIELD(RobotTelemetry,motor_pwm_left_permille), /* left_pwm */
        FIELD(RobotTelemetry,motor_pwm_right_permille), /* right_pwm */
        FIELD(RobotTelemetry,x_m), /* x_m */
        FIELD(RobotTelemetry,y_m), /* y_m */
        FIELD(RobotTelemetry,heading_rad), /* heading_rad */
        FIELD(RobotTelemetry,heading_gyro_rad), /* gyro_heading_rad */
        FIELD(RobotTelemetry,heading_encoder_rad), /* encoder_heading_rad */
    };
    put_fields(t,fields_10,NFIELDS(fields_10));
    /* Sensor order is left, front, right. Raw and last-good samples differ. */
    for(uint8_t k=0;k<3U;k++){
        put_word((uint32_t)(raw_mm[k])); /* raw_mm */
        put_word((uint32_t)(raw_status[k])); /* raw_status */
        put_word((uint32_t)(t->distance_mm[k])); /* mm */
        put_word((uint32_t)(t->tof_valid[k])); /* valid */
        put_word((uint32_t)(t->tof_online[k])); /* online */
        put_word((uint32_t)(t->tof_age_ms[k])); /* age_ms */
        put_word((uint32_t)(t->tof_reject_count[k])); /* rejects */
        put_word((uint32_t)(t->nav_range_state[k])); /* range */
    }
    /* R15 diagnostic extension: retain original live field order, then append. */
    static const uint16_t fields_11[]={
        FIELD(RobotTelemetry,r15.state), /* sensor_state */
        FIELD(RobotTelemetry,r15.cause), /* sensor_cause */
        FIELD(RobotTelemetry,r15.gyro_trusted), /* gyro_trusted */
        FIELD(RobotTelemetry,r15.quality_fault), /* gyro_quality_fault */
        FIELD(RobotTelemetry,r15.last_result), /* recovery_result */
        FIELD(RobotTelemetry,r15.i2c_source), /* i2c_source */
        FIELD(RobotTelemetry,r15.i2c_lines), /* i2c_lines */
        FIELD(RobotTelemetry,r15.i2c_state), /* i2c_state */
        FIELD(RobotTelemetry,r15.bus_lines_after), /* bus_lines_after */
        FIELD(RobotTelemetry,r15.calibration_samples), /* cal_samples */
        FIELD(RobotTelemetry,r15.calibration_span_raw), /* cal_span_raw */
        FIELD(RobotTelemetry,r15.attempts), /* recovery_attempts */
        FIELD(RobotTelemetry,r15.successes), /* recovery_successes */
        FIELD(RobotTelemetry,r15.failures), /* recovery_failures */
        FIELD(RobotTelemetry,r15.i2c_failures), /* i2c_failures */
        FIELD(RobotTelemetry,r15.i2c_error), /* i2c_error */
        FIELD(RobotTelemetry,r15.i2c_error_mask), /* i2c_error_mask */
        FIELD(RobotTelemetry,r15.fault_time_ms), /* sensor_fault_time_ms */
        FIELD(RobotTelemetry,r15.fault_gyro_age_ms), /* sensor_fault_gyro_age_ms */
        FIELD(RobotTelemetry,r15.calibration_std_dps), /* cal_std_dps */
        FIELD(RobotTelemetry,r15.gyro_encoder_error_deg), /* gyro_encoder_error_deg */
        FIELD(RobotTelemetry,gyro_raw_z), /* gyro_raw_z */
        FIELD(RobotTelemetry,gyro_bias_raw), /* gyro_bias_raw */
        FIELD(RobotTelemetry,gyro_z_rads), /* gyro_z_rads */
        FIELD(RobotTelemetry,gyro_read_failures), /* gyro_read_failures */
        FIELD(RobotTelemetry,gyro_sample_count), /* gyro_sample_count */
        FIELD(RobotTelemetry,gyro_gap_count), /* gyro_gap_count */
        FIELD(RobotTelemetry,gyro_max_gap_ms), /* gyro_max_gap_ms */
        FIELD(RobotTelemetry,r15.fault_front_mm), /* fault_front_mm */
        FIELD(RobotTelemetry,r15.fault_front_valid), /* fault_front_valid */
        FIELD(RobotTelemetry,r15.fault_gyro_encoder_error_deg), /* fault_gyro_encoder_error_deg */
        FIELD(RobotTelemetry,mission_recovery_state), 
        FIELD(RobotTelemetry,mission_pauses), 
        FIELD(RobotTelemetry,mission_resumes), 
        FIELD(RobotTelemetry,mission_pause_start_ms), 
        FIELD(RobotTelemetry,mission_pause_end_ms), 
        FIELD(RobotTelemetry,mission_pause_total_ms), 
        FIELD(RobotTelemetry,mission_drift_mm), 
        FIELD(RobotTelemetry,mission_drift_deg), 
    };
    put_fields(t,fields_11,NFIELDS(fields_11));
    put_float(fusion_diagnostics.kalman_gain);
    put_float(fusion_diagnostics.kalman_variance);
    static const uint16_t fields_12[]={
        FIELD(RobotTelemetry,r15.fast_attempts), 
        FIELD(RobotTelemetry,r15.fast_successes), 
        FIELD(RobotTelemetry,r15.fast_fallbacks), 
        FIELD(RobotTelemetry,r15.i2c_fault_class), 
    };
    put_fields(t,fields_12,NFIELDS(fields_12));
    static const uint16_t fields_13[]={
        FIELD(V53C1Snapshot,pose_corrected_mask), 
        FIELD(V53C1Snapshot,pose_delta_mm), 
        FIELD(V53C1Snapshot,pose_delta_deg), 
    };
    put_fields(s,fields_13,NFIELDS(fields_13));
    send_frame(now,LIVE_WORDS);
}

static void send_waypoint(uint8_t i,uint32_t now)
{
    const V53C1Snapshot *s=&v53c1_snapshot;
    const WaypointRecord *record=&records[i];
#if ROBOT_CONTINUOUS_COURSE
    const ArenaCell a=Continuous_LogCell(i);
    const ArenaCell b=Continuous_LogCell(i+1U);
#else
    const ArenaCell a=v53c_fixed_route.waypoints[i];
    const ArenaCell b=v53c_fixed_route.waypoints[i+1U];
#endif
    begin_frame(FRAME_WAYPOINT,WAYPOINT_WORDS);
    put_word((uint32_t)(record->time_ms)); /* time_ms */
    put_word((uint32_t)(s->run_start_ms)); /* run_start_ms */
    put_word((uint32_t)(i+1U)); /* waypoint */
    static const uint16_t status_fields[]={
        FIELD(V53C1Snapshot,segment_status[0]),FIELD(V53C1Snapshot,segment_reason[0]),
        FIELD(V53C1Snapshot,segment_duration_ms[0])
    };
    put_fields_i(s,status_fields,NFIELDS(status_fields),i);
    put_word((uint32_t)(a.x)); /* start_grid_x */
    put_word((uint32_t)(a.y)); /* start_grid_y */
    put_word((uint32_t)(b.x)); /* end_grid_x */
    put_word((uint32_t)(b.y)); /* end_grid_y */
    static const uint16_t motion_fields[]={
        FIELD(V53C1Snapshot,target_distance_mm[0]),FIELD(V53C1Snapshot,actual_distance_mm[0]),
        FIELD(V53C1Snapshot,target_heading_deg[0]),FIELD(V53C1Snapshot,target_turn_deg[0]),
        FIELD(V53C1Snapshot,commanded_turn_deg[0]),FIELD(V53C1Snapshot,actual_turn_deg[0]),
        FIELD(V53C1Snapshot,encoder_left[0]),FIELD(V53C1Snapshot,encoder_right[0]),
        FIELD(V53C1Snapshot,peak_pwm_left[0]),FIELD(V53C1Snapshot,peak_pwm_right[0])
    };
    put_fields_i(s,motion_fields,NFIELDS(motion_fields),i);
    put_float((record->x_m)); /* x_m */
    put_float((record->y_m)); /* y_m */
    put_float((record->heading_rad)); /* gyro_heading_rad */
    put_word((uint32_t)(record->hold_count)); /* hold_count */
    put_word((uint32_t)(record->resume_count)); /* resume_count */
    send_frame(now,WAYPOINT_WORDS);
}

static void send_config(uint32_t now)
{
    begin_frame(FRAME_CONFIG,CONFIG_WORDS);
    put_word((uint32_t)(now)); /* time_ms */
    static const union {uint32_t u;float f;} config[]={
        {.u=(uint32_t)(ROBOT_R14_BT_BAUD)}, /* baud */
        {.u=(uint32_t)(ROBOT_R14_BT_PERIOD_MS)}, /* period_ms */
        {.u=(uint32_t)(ROBOT_CONTINUOUS_COURSE?ROBOT_COURSE_SEGMENTS:ROBOT_V53D1_MAX_SEGMENTS)}, /* max_segments */
        {.f=(ROBOT_ENCODER_LEFT_CPR)}, /* cpr_left */
        {.f=(ROBOT_ENCODER_RIGHT_CPR)}, /* cpr_right */
        {.f=(ROBOT_WHEEL_RADIUS_M)}, /* wheel_radius_m */
        {.f=(ROBOT_WHEEL_BASE_M)}, /* wheel_base_m */
        {.f=(ROBOT_CONTINUOUS_COURSE?ROBOT_COURSE_CRUISE_RPM:ROBOT_V43_CRUISE_RPM)}, /* cruise_rpm */
        {.u=(uint32_t)(ROBOT_MOTION_PWM_LIMIT_PERMILLE)}, /* pwm_cap */
        {.u=(uint32_t)(ROBOT_TOF_STALE_TIMEOUT_MS)}, /* tof_stale_ms */
        {.u=(uint32_t)(ROBOT_TOF_MAX_VALID_MM)}, /* tof_max_mm */
        {.u=(uint32_t)(ROBOT_FRONT_STOP_MM)}, /* front_stop_mm */
        {.u=(uint32_t)(ROBOT_V51_FRONT_HARD_STOP_MM)}, /* hard_stop_mm */
        {.u=(uint32_t)(ROBOT_V51_FRONT_RELEASE_MARGIN_MM)}, /* release_margin_mm */
        {.u=(uint32_t)(ROBOT_V51_HOLD_TIMEOUT_MS)}, /* hold_timeout_ms */
        {.u=(uint32_t)(ROBOT_V51_CLEAR_CONFIRM_MS)}, /* clear_confirm_ms */
        {.f=(ROBOT_MOTION_TURN_MIN_DEG)}, /* turn_min_deg */
        {.u=(uint32_t)(ROBOT_V53D1_START_X_MM)}, /* start_x_mm */
        {.u=(uint32_t)(ROBOT_V53D1_START_Y_MM)}, /* start_y_mm */
        {.u=(uint32_t)(ROBOT_V53D1_START_HEADING_DEG)}, /* start_heading_deg */
        {.u=(uint32_t)(ARENA_CELL_MM)}, /* cell_mm */
        {.f=(ROBOT_V43_DISTANCE_TOL_MM)}, /* distance_tol_mm */
        {.u=(uint32_t)(ROBOT_D1_FIXED_ROUTE_NO_TOF!=1U)}, /* tof_enabled */
        {.u=(uint32_t)(ROBOT_MOTION_MAX_GYRO_AGE_MS)}, /* gyro_age_limit_ms */
        {.u=(uint32_t)(ROBOT_GYRO_MAX_AGE_MS)}, /* gyro_fusion_age_limit_ms */
        {.u=(uint32_t)(ROBOT_R15_GYRO_INTEGRATION_GAP_MS)}, /* gyro_gap_limit_ms */
        {.u=(uint32_t)(ROBOT_R15_CAL_SAMPLES)}, /* calibration_samples */
        {.u=(uint32_t)(ROBOT_R15_RECOVERY_ATTEMPTS)}, /* recovery_max_attempts */
        {.f=(ROBOT_R15_GYRO_DISAGREE_DEG)}, /* gyro_disagree_deg */
        {.f=(ROBOT_R15_GYRO_IDLE_DRIFT_DEG)}, /* gyro_idle_drift_deg */
        {.f=(ROBOT_R15_GYRO_FROZEN_ENCODER_DEG)}, /* gyro_frozen_encoder_deg */
        {.f=ROBOT_V42_KP}, 
        {.f=ROBOT_V42_KI}, 
        {.f=ROBOT_V42_FF_PERMILLE}, 
        {.f=ROBOT_R152_START_BOOST_S}, 
        {.u=ROBOT_V431_PWM_FLOOR_PERMILLE}, 
        {.u=ROBOT_V432_TURN_PWM_FLOOR_PERMILLE}, 
    };
    _Static_assert(sizeof(config)/sizeof(config[0])==CONFIG_WORDS-1U,"config field count");
    for(uint16_t k=0;k<CONFIG_WORDS-1U;k++)put_word(config[k].u);
    send_frame(now,CONFIG_WORDS);
}

static void observe_events(uint32_t now)
{
    const RobotTelemetry *t=&robot_telemetry;
    const V53C1Snapshot *s=&v53c1_snapshot;
    /* Capture HOLD even while a previous packet is still in DMA. */
    if(t->motion_hold_count!=seen_hold_count){
        seen_hold_count=t->motion_hold_count;
        hold=(HoldRecord){now,s->current_segment,s->phase,t->tof_valid[1],
                          t->nav_range_state[1],t->distance_mm[1],t->tof_age_ms[1]};
    }
    /* Executor retains the completed segment's final counts and actual
     * travel. Snapshot the estimated pose at the same waypoint transition. */
    if(captured<s->completed_segments && captured<V53C1_MAX_SEGMENTS){
        WaypointRecord *record=&records[captured++];
        *record=(WaypointRecord){now,t->motion_hold_count,t->motion_resume_count,
                                t->x_m,t->y_m,t->heading_fused_total_rad};
    }
}

static void send_dynamic(uint32_t now){
 const R162Snapshot *d=&r162_snapshot;
 begin_frame(FRAME_DYNAMIC,DYNAMIC_WORDS);
 put_word(now);
 put_word(v53c1_snapshot.run_start_ms);
 static const uint16_t dyn_fields_1[]={
  FIELD(R162Snapshot,state),
  FIELD(R162Snapshot,reason),
  FIELD(R162Snapshot,execute),
  FIELD(R162Snapshot,calibrated),
  FIELD(R162Snapshot,owns),
  FIELD(R162Snapshot,hit_count),
  FIELD(R162Snapshot,path_count),
  FIELD(R162Snapshot,path_index),
  FIELD(R162Snapshot,plan_serial),
  FIELD(R162Snapshot,replans),
  FIELD(R162Snapshot,plan_x),
  FIELD(R162Snapshot,plan_y),
 };
 put_fields(d,dyn_fields_1,NFIELDS(dyn_fields_1));
 put_float(d->exit_goal_x>=1275.0f&&d->exit_goal_x<=1725.0f?d->exit_goal_x:ROBOT_R164_EXIT_X_MM);
 put_float(75.0f);
 static const uint16_t dyn_fields_2[]={
  FIELD(R162Snapshot,last_leg_serial),
  FIELD(R162Snapshot,last_leg_index),
  FIELD(R162Snapshot,last_target_mm),
  FIELD(R162Snapshot,last_actual_mm),
  FIELD(R162Snapshot,last_pose_error),
  FIELD(R162Snapshot,last_target_deg),
  FIELD(R162Snapshot,last_actual_deg),
  FIELD(R162Snapshot,last_left),
  FIELD(R162Snapshot,last_right),
 };
 put_fields(d,dyn_fields_2,NFIELDS(dyn_fields_2));
 for(uint8_t k=0;k<4;k++){put_float(d->hits[k].x);put_float(d->hits[k].y);put_word(d->hits[k].side);}
 for(uint8_t k=0;k<ROBOT_R162_MAX_PATH;k++)put_word(d->path[k].x|((uint32_t)d->path[k].y<<8));
 static const uint16_t dyn_fields_3[]={
  FIELD(R162Snapshot,anchored),
  FIELD(R162Snapshot,zone),
  FIELD(R162Snapshot,trigger),
  FIELD(R162Snapshot,anchor_checked),
  FIELD(R162Snapshot,raw_x),
  FIELD(R162Snapshot,raw_y),
  FIELD(R162Snapshot,map_x),
  FIELD(R162Snapshot,map_y),
  FIELD(R162Snapshot,map_heading),
  FIELD(R162Snapshot,scale),
  FIELD(R162Snapshot,anchor_raw_x),
  FIELD(R162Snapshot,anchor_raw_y),
  FIELD(R162Snapshot,anchor_raw_heading),
 };
 put_fields(d,dyn_fields_3,NFIELDS(dyn_fields_3));
 put_float(ROBOT_CONTINUOUS_COURSE?ROBOT_V53D1_START_X_MM:R163_W2_X_MM);
 put_float(ROBOT_CONTINUOUS_COURSE?ROBOT_V53D1_START_Y_MM:R163_W2_Y_MM);
 put_float(ROBOT_CONTINUOUS_COURSE?ROBOT_V53D1_START_HEADING_DEG:R163_W2_HEADING_DEG);
 static const uint16_t dyn_fields_4[]={
  FIELD(R162Snapshot,max_update_ms),
  FIELD(R162Snapshot,pivot_active),
  FIELD(R162Snapshot,local_step_serial),
  FIELD(R162Snapshot,local_target_x),
  FIELD(R162Snapshot,local_target_y),
  FIELD(R162Snapshot,flow),
  FIELD(R162Snapshot,rolling_extensions),
  FIELD(R162Snapshot,exit_blocked_mask),
  FIELD(R162Snapshot,exit_replans),
 };
 put_fields(d,dyn_fields_4,NFIELDS(dyn_fields_4));
 send_frame(now,DYNAMIC_WORDS);
}

void R14Telemetry_Init(uint32_t now)
{
    sequence=0U; captured=0U; reported=0U; replay_index=0U; sent_config=0U;
    last_live_ms=now-ROBOT_R14_BT_PERIOD_MS;
    last_signature=0xffffffffU;
    last_config_ms=last_replay_ms=last_dyn_ms=now;last_dyn_sig=0xffffffffU;
    seen_hold_count=0U;
    memset(&hold,0,sizeof(hold));
    memset(records,0,sizeof(records));
    memset(raw_status,255,sizeof(raw_status));
    memset(raw_mm,0,sizeof(raw_mm));
    R14UartTx_Init();
}

void R14Telemetry_RecordRange(uint8_t sensor,uint8_t status,uint16_t mm)
{
    if(sensor>=3U)return;
    raw_status[sensor]=status;
    raw_mm[sensor]=mm;
}

void R14Telemetry_Update(uint32_t now,uint32_t gyro_age_ms)
{
    observe_events(now);
    if(!R14UartTx_Ready(now))return; /* never wait for DMA or for radio */
    const uint32_t signature=(uint32_t)v53c1_snapshot.state |
        ((uint32_t)v53c1_snapshot.phase<<4U) |
        ((uint32_t)v53c1_snapshot.current_segment<<9U) |
        ((uint32_t)robot_telemetry.motion_state<<16U) |
        ((uint32_t)robot_telemetry.nav_state<<20U) |
        ((uint32_t)d1_start_snapshot.state<<24U) |
        ((uint32_t)robot_telemetry.r15.state<<28U);
    /* At most one packet per invocation. Critical state is retained in
     * snapshots; completed waypoints are replayed even after a disconnect. */
    if(reported<captured){
        last_replay_ms=now;
        send_waypoint(reported++,now);
    }else if(!sent_config || (uint32_t)(now-last_config_ms)>=5000U){
        sent_config=1U; last_config_ms=now;
        send_config(now);
    }else if(captured>0U && (uint32_t)(now-last_replay_ms)>=ROBOT_R14_BT_REPLAY_MS){
        last_replay_ms=now;
        if(replay_index>=captured)replay_index=0U;
        send_waypoint(replay_index++,now);
    }else if((uint32_t)(now-last_live_ms)>=ROBOT_R14_BT_PERIOD_MS ||
             (signature!=last_signature &&
              (uint32_t)(now-last_live_ms)>=ROBOT_R14_BT_EVENT_MIN_MS)){
        last_live_ms=now; last_signature=signature;
        send_live(now,gyro_age_ms);
    }else if(r162_snapshot.initialized){
        const uint32_t ds=(uint32_t)r162_snapshot.state | ((uint32_t)r162_snapshot.reason<<4) |
          ((uint32_t)r162_snapshot.zone<<9) | ((uint32_t)r162_snapshot.anchor_checked<<11) |
          ((uint32_t)r162_snapshot.plan_serial<<12) | ((uint32_t)r162_snapshot.path_index<<16) |
          ((uint32_t)r162_snapshot.hit_count<<21) | ((uint32_t)r162_snapshot.pivot_active<<24) | ((r162_snapshot.local_step_serial&127U)<<25);
        if(now-last_dyn_ms>=ROBOT_R162_DIAG_PERIOD_MS ||
            (ds!=last_dyn_sig&&now-last_dyn_ms>=200U)){
            last_dyn_ms=now;last_dyn_sig=ds;send_dynamic(now);
        }
    }
}
#else
void R14Telemetry_Init(uint32_t now){(void)now;}
void R14Telemetry_RecordRange(uint8_t sensor,uint8_t status,uint16_t mm)
{(void)sensor;(void)status;(void)mm;}
void R14Telemetry_Update(uint32_t now,uint32_t gyro_age_ms){(void)now;(void)gyro_age_ms;}
#endif

