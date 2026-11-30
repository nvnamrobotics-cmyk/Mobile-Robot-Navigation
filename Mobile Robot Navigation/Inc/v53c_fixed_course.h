#ifndef V53C_FIXED_COURSE_H
#define V53C_FIXED_COURSE_H
#include "route_planner.h"
#include "continuous_course_config.h"
/* Planning ONLY: 17 verified nominal fixed blocks, no random obstacle hypothesis.
 * Five 600x600 mm regions plus U; choose NOMINAL start X=300mm (mapped to
 * cell-center 325mm) and staging goal X=1625mm,Y=75mm (NOT finish crossing).
 * Route auto-build is one-shot after startup; no motor commands. */
#define V53C_REGION_SIZE_MM 600U
#define V53C_FIXED_OBSTACLES 17U
#define V53C_START_CELL_X 6U
#define V53C_START_CELL_Y 22U
#if ROBOT_CONTINUOUS_COURSE
#define V53C_STAGE_CELL_X 26U
#else
#define V53C_STAGE_CELL_X 32U
#endif
#define V53C_STAGE_CELL_Y 22U
#define V53C_START_HEAD V53_HEAD_N
#define V53C_FIXED_PROFILE_ID 0x530C0017UL
/* Region numbering follows the user's drawing:
 * 1 left-bottom, 2 left-top, 3 mid-top, 4 right-top, 5 right-bottom.
 * Mid-bottom is the prohibited 600x600mm U zone. */
typedef struct{
  volatile uint32_t profile_id;
  volatile uint8_t build_attempted,arena_status,route_status,validate_status;
  volatile uint8_t region_start,region_goal,random_obstacle_mode;
  volatile uint16_t nodes,waypoints,legs,turns,diagonals;
  volatile uint32_t distance_mm_x10,revision;
  volatile uint16_t start_x_mm,start_y_mm,staging_x_mm,staging_y_mm;
} V53CFixedSnapshot;
extern V53CFixedSnapshot v53c_fixed_snapshot;
extern RoutePlan v53c_fixed_route;
void V53C_FixedRoutePreview_Build(void);
uint8_t V53C_RegionFromMm(uint16_t x_mm,uint16_t y_mm);
#endif
