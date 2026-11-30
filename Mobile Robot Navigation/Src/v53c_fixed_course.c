#include "v53c_fixed_course.h"
#include "v53a_map_profile.h"
#include "competition_arena.h"
#include <string.h>
V53CFixedSnapshot v53c_fixed_snapshot;
RoutePlan v53c_fixed_route;
uint8_t V53C_RegionFromMm(uint16_t x,uint16_t y){
  if(x>=1800U||y>=1200U)return 0U;
  if(y<600U){if(x<600U)return 1U;if(x<1200U)return 0U;return 5U;}
  if(x<600U)return 2U;
  if(x<1200U)return 3U;
  return 4U;
}
void V53C_FixedRoutePreview_Build(void){
  memset(&v53c_fixed_snapshot,0,sizeof(v53c_fixed_snapshot));
  v53c_fixed_snapshot.profile_id=V53C_FIXED_PROFILE_ID;
  v53c_fixed_snapshot.build_attempted=1U;
  v53c_fixed_snapshot.random_obstacle_mode=0U;
  v53c_fixed_snapshot.start_x_mm=325U;
  v53c_fixed_snapshot.start_y_mm=75U;
  v53c_fixed_snapshot.staging_x_mm=(uint16_t)(50U*V53C_STAGE_CELL_X+25U);
  v53c_fixed_snapshot.staging_y_mm=75U;
  v53c_fixed_snapshot.region_start=V53C_RegionFromMm(325U,75U);
  v53c_fixed_snapshot.region_goal=V53C_RegionFromMm(v53c_fixed_snapshot.staging_x_mm,75U);
  ArenaSurvey s;
  V53A_GetReferenceDraft(&s);
  s.start=(ArenaCell){V53C_START_CELL_X,V53C_START_CELL_Y};
  s.goal=(ArenaCell){V53C_STAGE_CELL_X,V53C_STAGE_CELL_Y};
  s.surveyed=1U; /* FIXED-only user-reviewed geometry, NOT full official survey */
  s.candidate_count=0U;
  ArenaPointMm p[ARENA_STATIC_OBSTACLES];
  const V53A_PointMm *points=V53A_ReferenceFixedMm();
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
    p[i].x_mm=points[i].x_mm;
    p[i].y_mm=points[i].y_from_bottom_mm;
  }
  ArenaResult ar=Arena_LoadFixedOnly(&s,p);
  v53c_fixed_snapshot.arena_status=(uint8_t)ar;
#if !ROBOT_CONTINUOUS_COURSE
  RoutePlan_Init(&v53c_fixed_route);
  if(ar!=ARENA_OK)return;
  V53RouteStatus rr=RoutePlan_Build(&v53c_fixed_route,s.start,s.goal,V53C_START_HEAD);
  v53c_fixed_snapshot.route_status=(uint8_t)rr;
  if(rr!=V53_ROUTE_READY)return;
  /* R16.7: shorter final approach. Apply only to the exact reviewed W6,W7,W8
   * pattern; the original lattice path is retained for RoutePlan_Validate.
   * Independently require grid swept clearance AND exact world geometry. */
  if(v53c_fixed_route.waypoint_count==9U){
    ArenaCell a=v53c_fixed_route.waypoints[6],b=v53c_fixed_route.waypoints[7],c=v53c_fixed_route.waypoints[8];
    if(a.x==26U&&a.y==17U&&b.x==31U&&b.y==18U&&c.x==32U&&c.y==22U){
      ArenaCell next={30U,17U};
      if(Arena_WorldSegmentClear(1325,325,1525,325)&&Arena_WorldSegmentClear(1525,325,1625,75))
        v53c_fixed_route.waypoints[7]=next;
      else {v53c_fixed_snapshot.route_status=V53_ROUTE_NO_PATH;return;}
    }else{v53c_fixed_snapshot.route_status=V53_ROUTE_INVALID;return;}
  }else{v53c_fixed_snapshot.route_status=V53_ROUTE_INVALID;return;}
  V53RouteStatus valid=RoutePlan_Validate(&v53c_fixed_route);
  v53c_fixed_snapshot.validate_status=(uint8_t)valid;
  v53c_fixed_snapshot.nodes=v53c_fixed_route.node_count;
  v53c_fixed_snapshot.waypoints=v53c_fixed_route.waypoint_count;
  v53c_fixed_snapshot.legs=v53c_fixed_route.leg_count;
  v53c_fixed_snapshot.turns=v53c_fixed_route.turn_count;
  v53c_fixed_snapshot.diagonals=v53c_fixed_route.diagonal_steps;
  v53c_fixed_snapshot.distance_mm_x10=v53c_fixed_route.total_distance_mm_x10;
  v53c_fixed_snapshot.revision=v53c_fixed_route.map_revision;
#endif
}
