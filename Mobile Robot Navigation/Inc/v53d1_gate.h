#ifndef V53D1_GATE_H
#define V53D1_GATE_H
#include <stdint.h>
/* Static preflight. Does NOT measure actual location: operator must place
 * robot center at (300,-50)mm, facing +Y (90 deg from +X). */
typedef struct {
 volatile uint32_t marker;
 volatile int16_t start_x_mm,start_y_mm;
 volatile int16_t initial_heading_deg;
 volatile uint8_t route_ready,output_enabled,execute_enabled,alignment_approved;
 volatile uint8_t max_segments,ready_for_sw1;
} V53D1Gate;
extern V53D1Gate v53d1_gate;
void V53D1_GateRefresh(void);
#endif
