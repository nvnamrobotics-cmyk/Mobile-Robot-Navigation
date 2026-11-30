#ifndef D1_START_LATCH_H
#define D1_START_LATCH_H
#include <stdint.h>
/* D1-R4: one deliberate SW1 press can wait briefly for safe preflight.
 * NO motor output here, and a confirmed hazard cancels pending intent.
 * Telemetry is retained until the next MCU reset. */
#define D1_START_PENDING_TIMEOUT_MS 1500U
#define D1_START_COUNTDOWN_MS 1000U
#define D1_START_RELEASE_STABLE_MS 100U
#define D1_START_BLOCK_CONFIG   (1U << 0) /* compile-time output/execute/alignment locked */
#define D1_START_BLOCK_ROUTE    (1U << 1) /* route not READY or invalid */
#define D1_START_BLOCK_SW2      (1U << 2)
#define D1_START_BLOCK_IR_RAW   (1U << 3)
#define D1_START_BLOCK_IR      (1U << 4) /* confirmed IR boundary */
#define D1_START_BLOCK_NAV      (1U << 5)
#define D1_START_BLOCK_MPU      (1U << 6)
#define D1_START_BLOCK_TOF      (1U << 7)
#define D1_START_BLOCK_GYRO     (1U << 8)
#define D1_START_BLOCK_MOTION   (1U << 9)
#define D1_START_BLOCK_FRONT_NEAR (1U << 10) /* confirmed close object */
#define D1_START_BLOCK_HEADING  (1U << 11)
#define D1_START_BLOCK_ROUTE_START (1U << 12) /* V53C1_Start() returned 0 */
#define D1_START_BLOCK_LOOP     (1U << 13) /* foreground delay > watchdog limit */
#define D1_START_BLOCK_SENSOR_READY (1U << 14) /* R15 recovery/quality verification */

typedef enum {
 D1_START_WAIT_RELEASE=0, D1_START_IDLE=1, D1_START_PENDING=2,
 D1_START_ACCEPTED=3, D1_START_EXPIRED=4, D1_START_CANCELLED=5,
 D1_START_REJECTED=6
} D1StartState;
typedef struct {
 volatile uint8_t state, pending, sw1_current, sw1_released;
 volatile uint8_t countdown_active;
 volatile uint32_t countdown_ms;
 volatile uint16_t last_block_mask, block_seen_mask;
 volatile uint32_t sw1_edges, last_sw1_ms, pending_age_ms;
 volatile uint32_t gate_checks, start_attempts, starts_accepted, starts_rejected;
 volatile uint32_t timeouts, hard_cancels;
 /* internal button edge / timeout data; do not write from debugger */
 uint8_t sw1_previous, release_timing;
 uint32_t request_ms, countdown_start_ms, release_ms;
} D1StartSnapshot;
extern D1StartSnapshot d1_start_snapshot;
void D1Start_Init(void);
/* True once to attempt the READY -> RUNNING transition; never drives PWM. */
uint8_t D1Start_Update(uint32_t now, uint8_t sw1, uint8_t hard_stop,
                       uint16_t block_mask);
void D1Start_OnResult(uint8_t accepted);
#endif
