#ifndef NAVIGATION_SAFETY_H
#define NAVIGATION_SAFETY_H
#include <stdint.h>
/* 0 unknown, 1 clear, 2 near, 3 lost sensor; independent per ToF. */
typedef enum { NAV_RANGE_UNKNOWN=0, NAV_RANGE_CLEAR=1, NAV_RANGE_NEAR=2, NAV_RANGE_LOST=3 } NavRangeState;
/* Motion decision: CLEAR full speed, CAUTION reduced speed, HOLD PWM=0. */
typedef enum { NAV_GO=0, NAV_CAUTION=1, NAV_HOLD=2 } NavDecision;
typedef struct {
  uint32_t ir_since_ms[2];
  uint32_t ir_released_ms[2];
  uint32_t front_clear_since_ms;
  uint32_t last_packet_ms[3];
  uint32_t near_events, uncertain_events, boundary_events;
  uint8_t ir_confirmed[2],ir_prev[2],front_prev;
  uint8_t range_state[3],decision;
  uint8_t front_ready;
  uint8_t front_soft_near_streak,front_release_streak;
  uint32_t front_soft_near_last_ms;
} NavigationSafety;
void NavigationSafety_Init(NavigationSafety *n,uint32_t now);
void NavigationSafety_IR(NavigationSafety *n,uint8_t left,uint8_t right,uint32_t now);
void NavigationSafety_ToF(NavigationSafety *n,uint8_t id,uint8_t online,uint8_t packet_received,
                          uint8_t range_status,uint16_t mm,uint32_t now);
void NavigationSafety_Evaluate(NavigationSafety *n,uint32_t now);
/* Use only for a validated, bounded designated entry/finish line crossing. */
void NavigationSafety_EvaluateLine(NavigationSafety *n,uint32_t now,uint8_t permitted_line);
#endif
