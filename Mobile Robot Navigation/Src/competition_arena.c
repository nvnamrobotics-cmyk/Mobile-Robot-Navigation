#include "competition_arena.h"
#include "robot_config.h"
#include <string.h>
#include <math.h>
/* No heap, no HAL, no connection to PWM. Bounded static memory. */
static ArenaSurvey active_survey;
static ArenaCell temporary[ARENA_MAX_TEMP];
static uint8_t temporary_count;
static uint8_t candidate_state[ARENA_RANDOM_SLOTS];
static uint8_t ready;
static uint8_t fixed_only_geometry;
static ArenaPointMm fixed_mm[ARENA_STATIC_OBSTACLES];
/* Physical cell-center path is checked every <=~10 mm. Adding 5 mm to the
 * 50 mm robot radius + 10 mm margin accounts for <=5 mm sample gap. */
#define R_PHYS_MM (ARENA_ROBOT_RADIUS_MM+ARENA_FIXED_MARGIN_MM+5U)
#define R_PHYS_SQ ((int32_t)R_PHYS_MM*(int32_t)R_PHYS_MM)
#define T14_INDEX 13U /* fixed_mm is ordered T1 through T17. */
#define T15_INDEX 14U
#define T16_INDEX 15U
#define T17_INDEX 16U
static int32_t dist_sq_rect(float px,float py,float x0,float y0,float x1,float y1){
  float dx=px<x0?x0-px:(px>x1?px-x1:0.0f);
  float dy=py<y0?y0-py:(py>y1?py-y1:0.0f);
  return (int32_t)(dx*dx+dy*dy); /* conservative truncation near boundary */
}
static uint8_t physical_xy_clear(float x,float y){
  const float r=(float)R_PHYS_MM;
  if(x<=r||x>=1800.0f-r||y<=r||y>=1200.0f-r)return 0U;
  if(dist_sq_rect(x,y,600,0,1200,600)<=R_PHYS_SQ)return 0U;
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
    float cx=(float)fixed_mm[i].x_mm,cy=(float)fixed_mm[i].y_mm;
    if(dist_sq_rect(x,y,cx-50,cy-50,cx+50,cy+50)<=R_PHYS_SQ)return 0U;
  }
  for(uint8_t i=0;i<temporary_count;i++){
    float cx=((float)temporary[i].x+0.5f)*50.0f;
    float cy=(23.5f-(float)temporary[i].y)*50.0f;
    if(dist_sq_rect(x,y,cx-50,cy-50,cx+50,cy+50)<=R_PHYS_SQ)return 0U;
  }
  return 1U;
}
/* No movement: called only from map planning, including LOS smoothing. */
static uint8_t physical_segment_mm(float x0,float y0,float x1,float y1){
  float dx=x1-x0,dy=y1-y0;
  float major=(dx<0?-dx:dx);float other=(dy<0?-dy:dy);
  if(other>major)major=other;
  uint16_t n=(uint16_t)(major/(float)ARENA_FIXED_SAMPLING_MM)+1U;
  if(n==0U)n=1U;
  for(uint16_t k=0;k<=n;k++){
    float t=(float)k/(float)n;
    if(!physical_xy_clear(x0+dx*t,y0+dy*t))return 0U;
  }
  return 1U;
}
static uint8_t physical_segment_guard(uint8_t ax,uint8_t ay,uint8_t bx,uint8_t by){
  return physical_segment_mm(((float)ax+0.5f)*50.0f,(23.5f-(float)ay)*50.0f,
       ((float)bx+0.5f)*50.0f,(23.5f-(float)by)*50.0f);
}
static uint32_t revision;
/* Exact segment-to-rectangle distance. Check segment endpoints, intersection
 * with the rectangle itself, and four rectangle corners projected to segment.
 * No dense sampling, heap, or square root, so foreground work is bounded. */
static float mm_min(float a,float b){return a<b?a:b;}
static float mm_max(float a,float b){return a>b?a:b;}
uint8_t Arena_SegmentAvoidsRect(float x,float y,float a,float b,float x0,float y0,float x1,float y1,float r){
 float r2=r*r;
 if(mm_max(x,a)<x0-r||mm_min(x,a)>x1+r||mm_max(y,b)<y0-r||mm_min(y,b)>y1+r)return 1U;
 if(dist_sq_rect(x,y,x0,y0,x1,y1)<=r2||dist_sq_rect(a,b,x0,y0,x1,y1)<=r2)return 0U;
 float dx=a-x,dy=b-y,len2=dx*dx+dy*dy;
 if(len2<0.00001f)return 1U;
 float lo=0,hi=1;
 uint8_t intersects=1;
 if(fabsf(dx)<0.00001f){if(x<x0||x>x1)intersects=0;}
 else{
  float t0=(x0-x)/dx,t1=(x1-x)/dx;
  lo=mm_max(lo,mm_min(t0,t1));hi=mm_min(hi,mm_max(t0,t1));
 }
 if(fabsf(dy)<0.00001f){if(y<y0||y>y1)intersects=0;}
 else{
  float t0=(y0-y)/dy,t1=(y1-y)/dy;
  lo=mm_max(lo,mm_min(t0,t1));hi=mm_min(hi,mm_max(t0,t1));
 }
 if(intersects&&lo<=hi)return 0U;
 for(uint8_t k=0;k<4;k++){
  float cx=(k&1U)?x1:x0,cy=(k&2U)?y1:y0;
  float t=mm_max(0.0f,mm_min(1.0f,((cx-x)*dx+(cy-y)*dy)/len2));
  float ex=x+t*dx-cx,ey=y+t*dy-cy;
  if(ex*ex+ey*ey<=r2)return 0U;
 }
 return 1U;
}
static uint8_t gate_x_clear(float x,ArenaGate gate){
 if(gate==ARENA_GATE_START)return x>=250.0f&&x<=420.0f;
 if(gate==ARENA_GATE_FINISH)return x>=1265.0f&&x<=1735.0f;
 return 0U;
}
static uint8_t gated_segment_clear(float x0,float y0,float x1,float y1,
                                   ArenaGate gate,float box_r,float exit_box_r,float t16_r){
  const float r=R_PHYS_MM;
  const float min_y=gate==ARENA_GATE_FINISH?ROBOT_R164_EXIT_MIN_Y_MM:-110.0f;
  if(!ready||!fixed_only_geometry||!isfinite(x0)||!isfinite(y0)||!isfinite(x1)||!isfinite(y1)||
     x0<=r||x0>=1800-r||x1<=r||x1>=1800-r||
     y0<min_y||y0>=1200-r||y1<min_y||y1>=1200-r)return 0U;
  if(y0<=r||y1<=r){
   if((y0<=r&&!gate_x_clear(x0,gate))||(y1<=r&&!gate_x_clear(x1,gate)))return 0U;
   if((y0<=r)!=(y1<=r)&&!gate_x_clear(x0+(r-y0)*(x1-x0)/(y1-y0),gate))return 0U;
  }
  if(!Arena_SegmentAvoidsRect(x0,y0,x1,y1,600,0,1200,600,r))return 0U;
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
   float x=fixed_mm[i].x_mm,y=fixed_mm[i].y_mm;
   /* The field log placed T14 returns west of the surveyed edge.
    * Reserve room on the west and north approaches of the detour. */
   float extra=box_r>r&&i==T14_INDEX?ROBOT_R162_T14_NW_MARGIN_MM:0.0f;
   float clearance=(i==T15_INDEX||i==T17_INDEX)?exit_box_r:box_r;
   if(i==T16_INDEX)clearance=t16_r;
   if(!Arena_SegmentAvoidsRect(x0,y0,x1,y1,x-50-extra,y-50,x+50,y+50+extra,clearance))return 0U;
  }
  for(uint8_t i=0;i<temporary_count;i++){
   float x=(temporary[i].x+0.5f)*50,y=(23.5f-temporary[i].y)*50;
   if(!Arena_SegmentAvoidsRect(x0,y0,x1,y1,x-50,y-50,x+50,y+50,r))return 0U;
  }
  return 1U;
}
uint8_t Arena_GatedSegmentClear(float x0,float y0,float x1,float y1,ArenaGate gate){
 return gated_segment_clear(x0,y0,x1,y1,gate,R_PHYS_MM,R_PHYS_MM,R_PHYS_MM);
}
uint8_t Arena_WorldSegmentClear(float x0,float y0,float x1,float y1){
 return Arena_GatedSegmentClear(x0,y0,x1,y1,ARENA_GATE_NONE);
}
uint8_t Arena_DetourSegmentClear(float x0,float y0,float x1,float y1){
 const float box_r=R_PHYS_MM+ROBOT_R162_FIXED_EXTRA_MM;
 return gated_segment_clear(x0,y0,x1,y1,ARENA_GATE_NONE,box_r,ROBOT_R162_EXIT_RUN_CLEARANCE_MM,box_r);
}
uint8_t Arena_DetourPlanSegmentClear(float x0,float y0,float x1,float y1){
 const float box_r=R_PHYS_MM+ROBOT_R162_FIXED_EXTRA_MM;
 return gated_segment_clear(x0,y0,x1,y1,ARENA_GATE_NONE,box_r,ROBOT_R162_EXIT_PLAN_CLEARANCE_MM,box_r);
}
uint8_t Arena_DetourExitClear(float x,float y){
 return gated_segment_clear(x,y,x,ROBOT_R164_EXIT_Y_MM,ARENA_GATE_FINISH,
                            R_PHYS_MM,R_PHYS_MM,ROBOT_R164_GATE_T16_CLEARANCE_MM);
}
float Arena_KnownRayRange(float ox,float oy,float ux,float uy,float max_mm){
 if(!ready||!fixed_only_geometry||!isfinite(ox)||!isfinite(oy)||!isfinite(ux)||!isfinite(uy)||
    !isfinite(max_mm)||max_mm<=0)return 0;
 float best=max_mm+1.0f;
 for(uint8_t j=0;j<ARENA_STATIC_OBSTACLES;j++){
  float cx=fixed_mm[j].x_mm,cy=fixed_mm[j].y_mm;
  float x0=cx-50,x1=cx+50,y0=cy-50,y1=cy+50;
  float lo=0,hi=mm_min(max_mm,best);
  if(fabsf(ux)<0.0001f){if(ox<x0||ox>x1)continue;}
  else{
   float a=(x0-ox)/ux,b=(x1-ox)/ux;
   lo=mm_max(lo,mm_min(a,b));hi=mm_min(hi,mm_max(a,b));
  }
  if(lo>hi)continue;
  if(fabsf(uy)<0.0001f){if(oy<y0||oy>y1)continue;}
  else{
   float a=(y0-oy)/uy,b=(y1-oy)/uy;
   lo=mm_max(lo,mm_min(a,b));hi=mm_min(hi,mm_max(a,b));
  }
  if(lo<=hi&&lo>0&&lo<best)best=lo;
 }
 return best<=max_mm?best:0;
}
uint8_t Arena_PointNearKnown(float x,float y,float margin){
  if(!ready||!fixed_only_geometry||!isfinite(x)||!isfinite(y)||!isfinite(margin)||
     margin<0.0f||margin>200.0f)return 1U;
  const int32_t sq=(int32_t)(margin*margin);
  if(x<=margin||x>=1800.0f-margin||y<=margin||y>=1200.0f-margin)return 1U;
  if(dist_sq_rect(x,y,600,0,1200,600)<=sq)return 1U;
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
    float cx=fixed_mm[i].x_mm,cy=fixed_mm[i].y_mm;
    if(dist_sq_rect(x,y,cx-50,cy-50,cx+50,cy+50)<=sq)return 1U;
  }
  return 0U;
}
static uint8_t in_grid(ArenaCell p){return p.x<GRID_W&&p.y<GRID_H;}
static uint8_t same(ArenaCell a,ArenaCell b){return a.x==b.x&&a.y==b.y;}
static uint8_t rect_valid(ArenaRect r){return r.x0<=r.x1&&r.y0<=r.y1&&r.x1<GRID_W&&r.y1<GRID_H;}
/* Unknown never overwrites already occupied static or boundary geometry. */
static void paint_box(int16_t x0,int16_t y0,int16_t x1,int16_t y1,uint8_t kind){
  if(x0<0)x0=0;
  if(y0<0)y0=0;
  if(x1>=GRID_W)x1=GRID_W-1;
  if(y1>=GRID_H)y1=GRID_H-1;
  for(int16_t y=y0;y<=y1;y++)for(int16_t x=x0;x<=x1;x++){
    if(kind!=GRID_UNKNOWN||Map_Get((uint8_t)x,(uint8_t)y)==GRID_FREE)
      Map_Set((uint8_t)x,(uint8_t)y,kind);
  }
}
static void inflate(ArenaCell p,uint8_t kind){
  paint_box((int16_t)p.x-ARENA_CLEARANCE_CELLS,(int16_t)p.y-ARENA_CLEARANCE_CELLS,
            (int16_t)p.x+ARENA_CLEARANCE_CELLS,(int16_t)p.y+ARENA_CLEARANCE_CELLS,kind);
}
static void populate(void){
  if(fixed_only_geometry){
    for(uint8_t y=0;y<GRID_H;y++)for(uint8_t x=0;x<GRID_W;x++){
      float cx=((float)x+0.5f)*50.0f;
      float cy=(23.5f-(float)y)*50.0f;
      Map_Set(x,y,physical_xy_clear(cx,cy)?GRID_FREE:GRID_OCCUPIED);
    }
    return;
  }
  for(uint8_t y=0;y<GRID_H;y++)for(uint8_t x=0;x<GRID_W;x++)Map_Set(x,y,GRID_FREE);
  for(uint8_t y=0;y<GRID_H;y++)for(uint8_t x=0;x<GRID_W;x++)
    if(x<ARENA_BODY_RADIUS_CELLS||y<ARENA_BODY_RADIUS_CELLS||
       x>=GRID_W-ARENA_BODY_RADIUS_CELLS||y>=GRID_H-ARENA_BODY_RADIUS_CELLS)
      Map_Set(x,y,GRID_OCCUPIED);
  ArenaRect r=active_survey.forbidden_u;
  paint_box((int16_t)r.x0-ARENA_BODY_RADIUS_CELLS,(int16_t)r.y0-ARENA_BODY_RADIUS_CELLS,
            (int16_t)r.x1+ARENA_BODY_RADIUS_CELLS,(int16_t)r.y1+ARENA_BODY_RADIUS_CELLS,
            GRID_OCCUPIED);
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++)inflate(active_survey.fixed[i],GRID_OCCUPIED);
  /* Known blocked takes priority over UNKNOWN, including overlap of candidate areas. */
  for(uint8_t i=0;i<active_survey.candidate_count;i++)
    if(candidate_state[i]==ARENA_CAND_BLOCKED)inflate(active_survey.candidate[i],GRID_OCCUPIED);
  for(uint8_t i=0;i<active_survey.candidate_count;i++)
    if(candidate_state[i]==ARENA_CAND_UNKNOWN)inflate(active_survey.candidate[i],GRID_UNKNOWN);
  for(uint8_t i=0;i<temporary_count;i++)inflate(temporary[i],GRID_OCCUPIED);
}
static void unload(void){
  ready=0;fixed_only_geometry=0U;Planner_SetSegmentGuard((PlannerSegmentGuard)0);
  Planner_SetOverlay((PlannerCellGuard)0,(PlannerSegmentGuard)0);
  temporary_count=0;memset(&active_survey,0,sizeof(active_survey));
  memset(candidate_state,0,sizeof(candidate_state));Map_ResetUnknown();revision++;
}
ArenaResult Arena_LoadSurvey(const ArenaSurvey *survey){
  unload();
  if(!survey||survey->surveyed!=1U)return ARENA_NOT_SURVEYED;
  if(!rect_valid(survey->forbidden_u)||!in_grid(survey->start)||
     !in_grid(survey->goal)||survey->candidate_count>ARENA_RANDOM_SLOTS)
    return ARENA_BAD_GEOMETRY;
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
    if(!in_grid(survey->fixed[i]))return ARENA_BAD_GEOMETRY;
    for(uint8_t j=0;j<i;j++)if(same(survey->fixed[i],survey->fixed[j]))return ARENA_BAD_GEOMETRY;
  }
  for(uint8_t i=0;i<survey->candidate_count;i++){
    if(!in_grid(survey->candidate[i]))return ARENA_BAD_GEOMETRY;
    for(uint8_t j=0;j<ARENA_STATIC_OBSTACLES;j++)
      if(same(survey->candidate[i],survey->fixed[j]))return ARENA_BAD_GEOMETRY;
    for(uint8_t j=0;j<i;j++)if(same(survey->candidate[i],survey->candidate[j]))
      return ARENA_BAD_GEOMETRY;
  }
  active_survey=*survey;populate();
  if(Map_Get(survey->start.x,survey->start.y)!=GRID_FREE||
     Map_Get(survey->goal.x,survey->goal.y)!=GRID_FREE){unload();return ARENA_START_OR_GOAL_BLOCKED;}
  ready=1;revision++;return ARENA_OK;
}
ArenaResult Arena_SetCandidate(uint8_t index,ArenaCandidateState state){
  if(!ready)return ARENA_NOT_SURVEYED;
  if(index>=active_survey.candidate_count||state>ARENA_CAND_BLOCKED)return ARENA_BAD_OBSERVATION;
  if(candidate_state[index]!=(uint8_t)state){candidate_state[index]=(uint8_t)state;populate();revision++;}
  return ARENA_OK;
}
ArenaCandidateState Arena_GetCandidate(uint8_t index){
  if(!ready||index>=active_survey.candidate_count)return ARENA_CAND_UNKNOWN;
  return (ArenaCandidateState)candidate_state[index];
}
uint8_t Arena_GetCandidateCount(void){return ready?active_survey.candidate_count:0U;}
ArenaResult Arena_AddTemporaryBlock(ArenaCell block){
  if(!ready)return ARENA_NOT_SURVEYED;
  if(!in_grid(block))return ARENA_BAD_GEOMETRY;
  for(uint8_t i=0;i<temporary_count;i++)if(same(temporary[i],block))return ARENA_OK;
  if(temporary_count>=ARENA_MAX_TEMP)return ARENA_BAD_GEOMETRY;
  temporary[temporary_count++]=block;populate();revision++;return ARENA_OK;
}
ArenaResult Arena_ClearTemporaryBlocks(void){
  if(!ready)return ARENA_NOT_SURVEYED;
  if(temporary_count){temporary_count=0;populate();revision++;}
  return ARENA_OK;
}
uint32_t Arena_GetRevision(void){return revision;}
uint8_t Arena_IsReady(void){return ready;}
uint8_t Arena_IsFree(ArenaCell p){return ready&&in_grid(p)&&Map_Get(p.x,p.y)==GRID_FREE;}
ArenaResult Arena_Route(ArenaCell from,ArenaCell to,uint16_t *nodes,uint16_t cap,uint16_t *length){
  if(length)*length=0;
  if(!ready)return ARENA_NOT_SURVEYED;
  if(!nodes||!length||cap==0||!in_grid(from)||!in_grid(to))return ARENA_BAD_GEOMETRY;
  if(!Arena_IsFree(from)||!Arena_IsFree(to))return ARENA_START_OR_GOAL_BLOCKED;
  if(cap<GRID_N)return ARENA_SHORT_BUFFER;
  *length=Planner_AStar(from.x,from.y,to.x,to.y,nodes,cap);
  return *length?ARENA_OK:ARENA_NO_ROUTE;
}

ArenaResult Arena_LoadFixedOnly(const ArenaSurvey *survey,
                               const ArenaPointMm centers[ARENA_STATIC_OBSTACLES]){
  unload();
  if(!survey||!centers||survey->surveyed!=1U)return ARENA_NOT_SURVEYED;
  if(survey->candidate_count!=0U || !rect_valid(survey->forbidden_u) ||
     !in_grid(survey->start)||!in_grid(survey->goal))return ARENA_BAD_GEOMETRY;
  for(uint8_t i=0;i<ARENA_STATIC_OBSTACLES;i++){
    if(centers[i].x_mm<50U||centers[i].x_mm>1750U||
       centers[i].y_mm<50U||centers[i].y_mm>1150U)return ARENA_BAD_GEOMETRY;
    for(uint8_t j=0;j<i;j++)if(centers[i].x_mm==centers[j].x_mm &&
          centers[i].y_mm==centers[j].y_mm)return ARENA_BAD_GEOMETRY;
  }
  active_survey=*survey;
  memcpy(fixed_mm,centers,sizeof(fixed_mm));
  fixed_only_geometry=1U;populate();
  if(Map_Get(survey->start.x,survey->start.y)!=GRID_FREE||
     Map_Get(survey->goal.x,survey->goal.y)!=GRID_FREE){unload();return ARENA_START_OR_GOAL_BLOCKED;}
  Planner_SetSegmentGuard(physical_segment_guard);
  ready=1U;revision++;return ARENA_OK;
}
