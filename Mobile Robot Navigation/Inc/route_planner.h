#ifndef ROUTE_PLANNER_H
#define ROUTE_PLANNER_H
#include <stdint.h>
#include "competition_arena.h"
/* V5.3-B: planner-only. GRID row Y increases downwards.
 * Eight headings go CLOCKWISE: E, SE, S, SW, W, NW, N, NE.
 * A positive signed turn is RIGHT on the map (opposite the physical
 * signed-angle convention from BM2.3). The motion adapter in V5.3-D
 * MUST explicitly convert heading/angle sign before calling motor APIs.
 * No automatic command dispatch is present here. */
#define ROUTE_MAX_LEGS 96U
#define ROUTE_MAX_WAYPOINTS 97U
#define ROUTE_MM_X10_CARDINAL 500U  /* 50.0mm */
#define ROUTE_MM_X10_DIAGONAL 707U  /* approx 70.7mm */
typedef enum {
  V53_ROUTE_UNCONFIGURED=0, V53_ROUTE_READY=1, V53_ROUTE_UNSURVEYED=2,
  V53_ROUTE_NO_PATH=3, V53_ROUTE_TOO_COMPLEX=4,
  V53_ROUTE_INVALID=5, V53_ROUTE_STALE=6
} V53RouteStatus;
typedef enum {
  V53_HEAD_E=0,V53_HEAD_SE=1,V53_HEAD_S=2,V53_HEAD_SW=3,
  V53_HEAD_W=4,V53_HEAD_NW=5,V53_HEAD_N=6,V53_HEAD_NE=7
} V53MapHeading;
typedef struct {
  ArenaCell endpoint;
  uint16_t cell_count;
  uint16_t distance_mm_x10;
  uint8_t heading;         /* V53MapHeading */
  int8_t turn_steps_45;    /* RIGHT positive; -3..+4; preceding turn */
} V53RouteLeg;
typedef struct {
  uint8_t state;
  ArenaCell start,goal;
  uint8_t start_heading;
  uint32_t map_revision;
  uint16_t node_count,leg_count,total_cells;
  uint16_t diagonal_steps,turn_count,uturn_count;
  uint32_t total_distance_mm_x10;
  /* Smooth path = cell-center points, first=start, last=goal.
   * LOS is supercover over inflated occupancy, never a direct motor command.
   * Adjacent points may have ANY angle, not limited to multiples of 45 deg. */
  uint16_t waypoint_count;
  ArenaCell waypoints[ROUTE_MAX_WAYPOINTS];
  V53RouteLeg legs[ROUTE_MAX_LEGS];
} RoutePlan;
void RoutePlan_Init(RoutePlan *route);
/* The entire survey and random-slot configuration must have been loaded. */
V53RouteStatus RoutePlan_Build(RoutePlan *route,
    ArenaCell start,ArenaCell goal,uint8_t start_heading);
/* Dynamic LOS smoothing with a maximum segment length in mm. */
V53RouteStatus RoutePlan_BuildLimited(RoutePlan *route,ArenaCell start,ArenaCell goal,uint8_t start_heading,uint16_t max_mm);
/* Invalidates on map change, blocked step or blocked smoothed segment. */
V53RouteStatus RoutePlan_Validate(RoutePlan *route);
#endif
