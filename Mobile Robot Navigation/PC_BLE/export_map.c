/* Host-only export of the actual fixed-course planner. No HAL or motors.
 * Compile via export_map.py. This file is outside the MCU source roots. */
#include <stdio.h>
#include "robot_config.h"
#include "v53c_fixed_course.h"
#include "v53a_map_profile.h"
#include "v53c1_route_executor.h"

int main(void)
{
  V53C_FixedRoutePreview_Build();
  V53C1_PreviewBuild();
  if(!v53c1_snapshot.route_valid || !Arena_IsReady())return 1;
  const V53A_PointMm *p=V53A_ReferenceFixedMm();
  ArenaSurvey draft;
  V53A_GetReferenceDraft(&draft);
  printf("{\n");
  printf("\"profile\":\"R167_TURN_AND_SAFE_W7\",\"width_mm\":%u,\"height_mm\":%u,"
         "\"cell_mm\":%u,\"grid_w\":%u,\"grid_h\":%u,\n",
         V53A_ARENA_WIDTH_MM,V53A_ARENA_HEIGHT_MM,ARENA_CELL_MM,GRID_W,GRID_H);
  printf("\"start\":{\"x\":%d,\"y\":%d,\"heading_deg\":%d},"
         "\"staging\":{\"x\":%u,\"y\":%u},\n",
         ROBOT_V53D1_START_X_MM,ROBOT_V53D1_START_Y_MM,ROBOT_V53D1_START_HEADING_DEG,
         v53c_fixed_snapshot.staging_x_mm,v53c_fixed_snapshot.staging_y_mm);
  printf("\"entry\":{\"x\":%.1f,\"y\":%.1f,\"target_mm\":%.1f},\"finish\":{\"x\":%.1f,\"y\":%.1f,\"line_y\":0,\"opening_x0\":1200,\"opening_x1\":1800},\n",
         (double)ROBOT_R164_ENTRY_X_MM,(double)ROBOT_R164_ENTRY_Y_MM,(double)ROBOT_R164_ENTRY_ENCODER_MM,
         (double)ROBOT_R164_EXIT_X_MM,(double)ROBOT_R164_EXIT_Y_MM);
  printf("\"robot_radius_mm\":%u,\"fixed_margin_mm\":%u,"
         "\"tof_stale_ms\":%u,\"tof_max_mm\":%u,\"front_stop_mm\":%u,"
         "\"period_ms\":%u,\"cruise_rpm\":%.3f,\"max_segments\":%u,\n",
         ARENA_ROBOT_RADIUS_MM,ARENA_FIXED_MARGIN_MM,ROBOT_TOF_STALE_TIMEOUT_MS,
         ROBOT_TOF_MAX_VALID_MM,ROBOT_FRONT_STOP_MM,ROBOT_R14_BT_PERIOD_MS,
         (double)ROBOT_V43_CRUISE_RPM,ROBOT_V53D1_MAX_SEGMENTS);
  printf("\"forbidden\":{\"x\":%u,\"y\":%u,\"w\":%u,\"h\":%u},\n",
         draft.forbidden_u.x0*ARENA_CELL_MM,
         (GRID_H-1U-draft.forbidden_u.y1)*ARENA_CELL_MM,
         (draft.forbidden_u.x1-draft.forbidden_u.x0+1U)*ARENA_CELL_MM,
         (draft.forbidden_u.y1-draft.forbidden_u.y0+1U)*ARENA_CELL_MM);
  printf("\"fixed\":[");
  for(unsigned i=0;i<V53A_FIXED_COUNT;i++)
    printf("%s{\"id\":\"T%u\",\"x\":%u,\"y\":%u,\"size_mm\":%u}",
           i?",":"",i+1,p[i].x_mm,p[i].y_from_bottom_mm,V53A_REQUIRED_OBSTACLE_MM);
  printf("],\n\"grid\":[");
  for(unsigned y=0;y<GRID_H;y++){
    printf("%s[",y?",":"");
    for(unsigned x=0;x<GRID_W;x++)printf("%s%u",x?",":"",Map_Get(x,y));
    printf("]");
  }
  printf("],\n\"waypoints\":[");
  for(unsigned i=0;i<v53c_fixed_route.waypoint_count;i++){
    const ArenaCell c=v53c_fixed_route.waypoints[i];
    printf("%s{\"id\":%u,\"gx\":%u,\"gy\":%u,\"x\":%.1f,\"y\":%.1f}",
           i?",":"",i,c.x,c.y,i==0?ROBOT_R164_ENTRY_X_MM:(c.x+0.5)*ARENA_CELL_MM,
           (GRID_H-c.y-0.5)*ARENA_CELL_MM);
  }
  printf("],\n\"legs\":[");
  for(unsigned i=0;i<v53c1_snapshot.segment_count;i++)
    printf("%s{\"segment\":%u,\"target_mm\":%.5f,\"heading_deg\":%.5f,\"turn_deg\":%.5f}",
           i?",":"",i,(double)v53c1_snapshot.target_distance_mm[i],
           (double)v53c1_snapshot.target_heading_deg[i],(double)v53c1_snapshot.target_turn_deg[i]);
  printf("],\n\"random_slots\":[],\"random_slots_surveyed\":false}\n");
  return 0;
}
