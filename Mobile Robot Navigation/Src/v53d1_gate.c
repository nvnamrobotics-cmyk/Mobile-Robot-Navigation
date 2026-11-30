#include "v53d1_gate.h"
#include "robot_config.h"
#include "v53c1_route_executor.h"
#include "v53c_fixed_course.h"
V53D1Gate v53d1_gate;
void V53D1_GateRefresh(void){
 v53d1_gate.marker=0x530D1001UL;
 v53d1_gate.start_x_mm=ROBOT_V53D1_START_X_MM;
 v53d1_gate.start_y_mm=ROBOT_V53D1_START_Y_MM;
 v53d1_gate.initial_heading_deg=ROBOT_V53D1_START_HEADING_DEG;
 v53d1_gate.route_ready=(uint8_t)(v53c1_snapshot.state==V53C1_READY &&
   v53c1_snapshot.route_valid && v53c1_snapshot.segment_count==8U &&
   v53c_fixed_snapshot.validate_status==1U);
 v53d1_gate.output_enabled=(uint8_t)(ROBOT_MOTION_OUTPUT_ENABLE==1U);
 v53d1_gate.execute_enabled=(uint8_t)(ROBOT_V53C1_EXECUTE_ENABLE==1U);
 v53d1_gate.alignment_approved=(uint8_t)(ROBOT_V53C1_START_ALIGNMENT_CONFIRMED==1U);
 v53d1_gate.max_segments=(uint8_t)ROBOT_V53D1_MAX_SEGMENTS;
 v53d1_gate.ready_for_sw1=(uint8_t)(v53d1_gate.route_ready &&
   v53d1_gate.output_enabled && v53d1_gate.execute_enabled &&
   v53d1_gate.alignment_approved);
}
