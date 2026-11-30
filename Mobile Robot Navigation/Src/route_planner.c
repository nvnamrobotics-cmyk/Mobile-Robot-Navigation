#include "route_planner.h"
#include <string.h>
/* Single bounded .bss scratch; no heap. */
static uint16_t path_scratch[GRID_N];
static const int8_t step_x[8]={1,1,0,-1,-1,-1,0,1};
static const int8_t step_y[8]={0,1,1,1,0,-1,-1,-1};
static uint8_t valid_cell(ArenaCell c){return c.x<GRID_W&&c.y<GRID_H;}
static uint8_t same(ArenaCell a,ArenaCell b){return a.x==b.x&&a.y==b.y;}
static ArenaCell from_index(uint16_t node){
  ArenaCell c={(uint8_t)(node%GRID_W),(uint8_t)(node/GRID_W)};return c;
}
static uint8_t path_heading(uint16_t a,uint16_t b,uint8_t *heading){
  if(a>=GRID_N||b>=GRID_N||!heading)return 0U;
  int16_t dx=(int16_t)(b%GRID_W)-(int16_t)(a%GRID_W);
  int16_t dy=(int16_t)(b/GRID_W)-(int16_t)(a/GRID_W);
  for(uint8_t d=0;d<8;d++)if(dx==step_x[d]&&dy==step_y[d]){
    *heading=d;return 1U;
  }
  return 0U;
}
static int8_t turn_from(uint8_t prior,uint8_t next){
  int8_t diff=(int8_t)((next+8U-prior)%8U);
  return diff>4?(int8_t)(diff-8):diff;
}
static void clear_plan(RoutePlan *r,V53RouteStatus s){
  memset(r,0,sizeof(*r));r->state=(uint8_t)s;
}
void RoutePlan_Init(RoutePlan *r){if(r)clear_plan(r,V53_ROUTE_UNCONFIGURED);}
static uint8_t smooth_waypoints(RoutePlan *r,uint16_t nodes,uint16_t max_mm){
  r->waypoint_count=1U;r->waypoints[0]=from_index(path_scratch[0]);
  uint16_t i=0U;
  while(i+1U<nodes){
    uint16_t farthest=i+1U;
    const ArenaCell a=from_index(path_scratch[i]);
    /* Farthest visible node gives a deterministic, non-optimal shortcut.
     * This is NOT Theta* and makes no promise of globally optimal time. */
    for(uint16_t k=(uint16_t)(nodes-1U);k>i+1U;k--){
      ArenaCell b=from_index(path_scratch[k]);
      int32_t dx=((int32_t)b.x-a.x)*50,dy=((int32_t)b.y-a.y)*50;
      if(max_mm && dx*dx+dy*dy>(int32_t)max_mm*max_mm)continue;
      if(Planner_SegmentClear(a.x,a.y,b.x,b.y)){farthest=k;break;}
    }
    if(r->waypoint_count>=ROUTE_MAX_WAYPOINTS)return 0U;
    r->waypoints[r->waypoint_count++]=from_index(path_scratch[farthest]);
    i=farthest;
  }
  return 1U;
}
V53RouteStatus RoutePlan_BuildLimited(RoutePlan *r,ArenaCell start,ArenaCell goal,uint8_t heading,uint16_t max_mm){
  if(!r)return V53_ROUTE_INVALID;
  clear_plan(r,V53_ROUTE_INVALID);
  if(!Arena_IsReady()){r->state=V53_ROUTE_UNSURVEYED;return V53_ROUTE_UNSURVEYED;}
  if(heading>V53_HEAD_NE||!valid_cell(start)||!valid_cell(goal))return V53_ROUTE_INVALID;
  uint16_t n=0;
  ArenaResult rc=Arena_Route(start,goal,path_scratch,GRID_N,&n);
  if(rc==ARENA_NOT_SURVEYED){r->state=V53_ROUTE_UNSURVEYED;return V53_ROUTE_UNSURVEYED;}
  if(rc==ARENA_NO_ROUTE||rc==ARENA_START_OR_GOAL_BLOCKED){r->state=V53_ROUTE_NO_PATH;return V53_ROUTE_NO_PATH;}
  if(rc!=ARENA_OK||n==0U)return V53_ROUTE_INVALID;
  r->start=start;r->goal=goal;r->start_heading=heading;
  r->map_revision=Arena_GetRevision();r->node_count=n;
  if(!smooth_waypoints(r,n,max_mm)){clear_plan(r,V53_ROUTE_TOO_COMPLEX);return V53_ROUTE_TOO_COMPLEX;}
  if(n==1U){r->state=V53_ROUTE_READY;return V53_ROUTE_READY;}
  uint8_t last_heading=heading,heading_for_leg=0U;
  for(uint16_t i=1;i<n;i++){
    uint8_t d;
    if(!path_heading(path_scratch[i-1U],path_scratch[i],&d)){
      clear_plan(r,V53_ROUTE_INVALID);return V53_ROUTE_INVALID;
    }
    if(i==1U||d!=heading_for_leg){
      if(r->leg_count>=ROUTE_MAX_LEGS){clear_plan(r,V53_ROUTE_TOO_COMPLEX);return V53_ROUTE_TOO_COMPLEX;}
      V53RouteLeg *leg=&r->legs[r->leg_count++];
      memset(leg,0,sizeof(*leg));leg->heading=d;
      leg->turn_steps_45=turn_from(last_heading,d);
      if(leg->turn_steps_45!=0){r->turn_count++;if(leg->turn_steps_45==4)r->uturn_count++;}
      heading_for_leg=d;
    }
    V53RouteLeg *leg=&r->legs[r->leg_count-1U];
    uint16_t mm_x10=(d&1U)?ROUTE_MM_X10_DIAGONAL:ROUTE_MM_X10_CARDINAL;
    leg->cell_count++;leg->distance_mm_x10=(uint16_t)(leg->distance_mm_x10+mm_x10);
    leg->endpoint=from_index(path_scratch[i]);
    r->total_cells++;r->total_distance_mm_x10+=mm_x10;
    if(d&1U)r->diagonal_steps++;
    last_heading=d;
  }
  r->state=V53_ROUTE_READY;
  return V53_ROUTE_READY;
}
V53RouteStatus RoutePlan_Build(RoutePlan *r,ArenaCell start,ArenaCell goal,uint8_t heading){return RoutePlan_BuildLimited(r,start,goal,heading,0U);}
V53RouteStatus RoutePlan_Validate(RoutePlan *r){
  if(!r)return V53_ROUTE_INVALID;
  if(r->state!=V53_ROUTE_READY)return (V53RouteStatus)r->state;
  if(!Arena_IsReady()||r->map_revision!=Arena_GetRevision())goto stale;
  ArenaCell p=r->start;
  if(!valid_cell(p)||!Arena_IsFree(p)||!valid_cell(r->goal))goto stale;
  if(r->waypoint_count==0U||r->waypoint_count>ROUTE_MAX_WAYPOINTS||
     !same(r->waypoints[0],r->start)||
     !same(r->waypoints[r->waypoint_count-1U],r->goal))goto stale;
  for(uint16_t i=1;i<r->waypoint_count;i++){
    ArenaCell a=r->waypoints[i-1U],b=r->waypoints[i];
    if(same(a,b)||!Planner_SegmentClear(a.x,a.y,b.x,b.y))goto stale;
  }
  if(r->leg_count==0U){
    if(!same(p,r->goal)||r->total_cells!=0U||r->node_count!=1U||
       r->waypoint_count!=1U||r->total_distance_mm_x10!=0U)goto stale;
    return V53_ROUTE_READY;
  }
  uint16_t traversed=0U,diagonals=0U,turns=0U,uturns=0U;
  uint32_t total_mm=0U;
  uint8_t heading=r->start_heading;
  for(uint16_t i=0;i<r->leg_count;i++){
    const V53RouteLeg *leg=&r->legs[i];
    if(leg->heading>V53_HEAD_NE||leg->cell_count==0U||
       leg->turn_steps_45!=turn_from(heading,leg->heading))goto stale;
    if(leg->turn_steps_45!=0){turns++;if(leg->turn_steps_45==4)uturns++;}
    uint16_t mm_x10=(leg->heading&1U)?ROUTE_MM_X10_DIAGONAL:ROUTE_MM_X10_CARDINAL;
    if((uint32_t)leg->cell_count*mm_x10!=leg->distance_mm_x10)goto stale;
    for(uint16_t k=0;k<leg->cell_count;k++){
      int16_t nx=(int16_t)p.x+step_x[leg->heading];
      int16_t ny=(int16_t)p.y+step_y[leg->heading];
      if(nx<0||nx>=GRID_W||ny<0||ny>=GRID_H)goto stale;
      if(!Arena_IsFree((ArenaCell){(uint8_t)nx,(uint8_t)ny}))goto stale;
      if(step_x[leg->heading]!=0 && step_y[leg->heading]!=0){
        if(!Arena_IsFree((ArenaCell){(uint8_t)nx,p.y}) ||
           !Arena_IsFree((ArenaCell){p.x,(uint8_t)ny}))goto stale;
        diagonals++;
      }
      p=(ArenaCell){(uint8_t)nx,(uint8_t)ny};
      traversed++;total_mm+=mm_x10;
    }
    if(!same(p,leg->endpoint))goto stale;
    heading=leg->heading;
  }
  if(!same(p,r->goal)||traversed!=r->total_cells||
     (uint16_t)(traversed+1U)!=r->node_count||
     diagonals!=r->diagonal_steps||total_mm!=r->total_distance_mm_x10||
     turns!=r->turn_count||uturns!=r->uturn_count)goto stale;
  return V53_ROUTE_READY;
stale:
  r->state=V53_ROUTE_STALE;return V53_ROUTE_STALE;
}
