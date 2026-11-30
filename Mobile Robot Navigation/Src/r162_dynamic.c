#include "r162_dynamic.h"
#include "continuous_course.h"
#include "v53c1_route_executor.h"
#include "v53c_fixed_course.h"
#include "navigation_safety.h"
#include <math.h>
#include "robot_math.h"
#include <string.h>
#define RAD 0.01745329252f
#define DEG 57.295779513f
#define R162_FIRST_SEGMENT 2U /* W2 -> W3, zero-based */
#define R162_WAIT_MS 10000U
R162Snapshot r162_snapshot;
typedef enum {CANDIDATE_NEW,CANDIDATE_STATIC,CANDIDATE_EDGE} CandidateKind;
typedef struct {uint32_t stamp;float x,y;uint8_t count,kind;} Candidate;
static Candidate candidates[3];
#if ROBOT_CONTINUOUS_COURSE
typedef struct {uint32_t stamp;float x,y,bearing;} EdgeObservation;
static EdgeObservation edge_observations[3];

static uint8_t related_edge(const EdgeObservation *e,float x,float y,uint32_t stamp)
{
 float dx=x-e->x,dy=y-e->y;
 return e->stamp&&stamp-e->stamp<=ROBOT_R162_EDGE_MEMORY_MS&&
    dx*dx+dy*dy<=ROBOT_R162_EDGE_MATCH_MM*ROBOT_R162_EDGE_MATCH_MM;
}

static uint8_t distinct_view(float x,float y,float bearing,uint32_t stamp)
{
 uint8_t associated=0;
 for(uint8_t k=0;k<3;k++){
  const EdgeObservation *e=&edge_observations[k];
  if(!related_edge(e,x,y,stamp))continue;
  if(fabsf(RobotMath_Wrap180(bearing-e->bearing))>=ROBOT_R162_EDGE_VIEW_DEG)return 1U;
  associated=1U;
 }
 return !associated;
}
#endif
#if ROBOT_CONTINUOUS_COURSE
static uint16_t route_nodes[GRID_N];
#else
static RoutePlan plan;
#endif
static uint8_t pending,overflow,corrections,was_hold,preview_pending,changed;
static uint32_t run_id,phase_ms,still_ms,clear_ms,seen_motion;
#if R163_PROFILE_VERIFIED && !ROBOT_CONTINUOUS_COURSE
static uint32_t gate_since,gate_stamp[3];
static uint8_t gate_done,gate_count[3];
#endif
static int32_t still_l,still_r;
static float step_target_x,step_target_y;
static uint8_t clearance_mode,avoid_departure,short_advance;
static uint32_t last_extend_ms;
static float avoid_heading;
static ArenaCell avoid_start;
static float center_x(ArenaCell p){return (p.x+0.5f)*50.0f;}
static float center_y(ArenaCell p){return (23.5f-p.y)*50.0f;}
static float distance(float x,float y,float a,float b){return RobotMath_NormMm(x-a,y-b);}
#define wrap RobotMath_Wrap180
static uint8_t pose_ok(const R162Input *i){
 return i->gyro_ok&&i->gyro_age<=ROBOT_MOTION_MAX_GYRO_AGE_MS&&isfinite(i->x)&&isfinite(i->y)&&
 i->x>=0&&i->x<1800&&i->y>=0&&i->y<1200&&isfinite(i->heading_deg)&&
 isfinite(i->gyro_rad)&&fabsf(wrap(i->heading_deg-i->gyro_world_deg))<=8.0f&&
 fabsf(i->gyro_consistency_deg)<=ROBOT_POSE_GYRO_CONSISTENCY_MAX_DEG;
}
static uint8_t point_clear_against(float x,float y,float hx,float hy){
 const float r=ARENA_ROBOT_RADIUS_MM+ARENA_FIXED_MARGIN_MM+5.0f+ROBOT_R162_POSE_MARGIN_MM;
 float dx=fmaxf(0,fabsf(x-hx)-ROBOT_R162_HIT_EXTENT_MM);
 float dy=fmaxf(0,fabsf(y-hy)-ROBOT_R162_HIT_EXTENT_MM);
 return dx*dx+dy*dy>r*r;
}
static uint8_t hit_clear(float x,float y){
 for(uint8_t n=0;n<r162_snapshot.hit_count;n++)
  if(!point_clear_against(x,y,r162_snapshot.hits[n].x,r162_snapshot.hits[n].y))return 0U;
 return 1U;
}
static uint8_t candidate_conflict(float x,float y,float a,float b,float hx,float hy){
 const float e=ROBOT_R162_HIT_EXTENT_MM;
 const float r=ARENA_ROBOT_RADIUS_MM+ARENA_FIXED_MARGIN_MM+5.0f+ROBOT_R162_POSE_MARGIN_MM;
 return !Arena_SegmentAvoidsRect(x,y,a,b,hx-e,hy-e,hx+e,hy+e,r);
}
static uint8_t hit_segment(float x,float y,float a,float b){
 for(uint8_t k=0;k<r162_snapshot.hit_count;k++)
  if(candidate_conflict(x,y,a,b,r162_snapshot.hits[k].x,r162_snapshot.hits[k].y))return 0U;
 return 1U;
}
static uint8_t cell_guard(uint8_t x,uint8_t y){ArenaCell p={x,y};return hit_clear(center_x(p),center_y(p));}
static uint8_t segment_clear(float x,float y,float a,float b){
#if ROBOT_CONTINUOUS_COURSE
 return Arena_DetourSegmentClear(x,y,a,b)&&hit_segment(x,y,a,b);
#else
 return Arena_WorldSegmentClear(x,y,a,b)&&hit_segment(x,y,a,b);
#endif
}
static uint8_t plan_segment_clear(float x,float y,float a,float b){
#if ROBOT_CONTINUOUS_COURSE
 return Arena_DetourPlanSegmentClear(x,y,a,b)&&hit_segment(x,y,a,b);
#else
 return segment_clear(x,y,a,b);
#endif
}
static uint8_t segment_guard(uint8_t ax,uint8_t ay,uint8_t bx,uint8_t by){
 ArenaCell a={ax,ay},b={bx,by};
 if(avoid_departure&&ax==avoid_start.x&&ay==avoid_start.y&&
    fabsf(wrap(atan2f(center_y(b)-center_y(a),center_x(b)-center_x(a))*DEG-avoid_heading))<40.0f)return 0;
 return plan_segment_clear(center_x(a),center_y(a),center_x(b),center_y(b));
}
void R162_Init(void){
 memset(&r162_snapshot,0,sizeof(r162_snapshot));memset(candidates,0,sizeof(candidates));
#if ROBOT_CONTINUOUS_COURSE
 memset(edge_observations,0,sizeof(edge_observations));
 Planner_SetOverlay(0,0);
#endif
 r162_snapshot.initialized=1U;r162_snapshot.execute=ROBOT_R162_EXECUTE_REPLAN;
#if ROBOT_CONTINUOUS_COURSE
 /* The arena transform is identity after the SW1 origin reset. The legacy
  * field marks an active arena transform, independent of ToF measurement. */
 r162_snapshot.anchored=r162_snapshot.execute&&v53c1_snapshot.state==V53C1_RUNNING;
 r162_snapshot.calibrated=r162_snapshot.anchor_checked=r162_snapshot.anchored;
 r162_snapshot.anchor_raw_x=ROBOT_V53D1_START_X_MM;
 r162_snapshot.anchor_raw_y=ROBOT_V53D1_START_Y_MM;
 r162_snapshot.anchor_raw_heading=ROBOT_V53D1_START_HEADING_DEG;
#else
 r162_snapshot.calibrated=ROBOT_R162_MOUNTS_CONFIRMED&&ROBOT_R162_POSE_CONFIRMED;
#endif
 pending=overflow=corrections=was_hold=preview_pending=changed=clearance_mode=avoid_departure=short_advance=0U;step_target_x=step_target_y=0;
 run_id=phase_ms=still_ms=clear_ms=seen_motion=0;
 r162_snapshot.scale=1.0f;r162_snapshot.exit_goal_x=ROBOT_R164_EXIT_X_MM;last_extend_ms=0;
#if R163_PROFILE_VERIFIED && !ROBOT_CONTINUOUS_COURSE
 gate_since=0;gate_done=0;memset(gate_stamp,0,sizeof(gate_stamp));memset(gate_count,0,sizeof(gate_count));
#endif
 if(!ROBOT_CONTINUOUS_COURSE&&!r162_snapshot.execute)r162_snapshot.reason=R163_CAL_REQUIRED;
}
static uint8_t find_plan_start(float x,float y,ArenaCell *start,uint8_t needs_connector){
 R162Snapshot *s=&r162_snapshot;
 s->path_count=s->path_index=0;s->plan_x=x;s->plan_y=y;s->plan_serial++;
 if(!isfinite(x)||!isfinite(y)||x<0||x>=1800||y<0||y>=1200){s->reason=R162_BAD_POSE;return 0;}
 if(!segment_clear(x,y,x,y)){s->reason=R162_BAD_POSE;return 0;}
 float best=ROBOT_R163_PATH_MAX_START_OFFSET_MM+0.001f;
 uint8_t found=0;
 int16_t ix=(int16_t)(x/50),iy=23-(int16_t)(y/50);
 for(int16_t cy=iy-2;cy<=iy+2;cy++)for(int16_t cx=ix-2;cx<=ix+2;cx++){
  if(cx<0||cx>=GRID_W||cy<0||cy>=GRID_H)continue;
  ArenaCell c={(uint8_t)cx,(uint8_t)cy};
  if(!Arena_IsFree(c))continue;
  const float a=center_x(c),b=center_y(c);
  float d=distance(x,y,a,b);
  if(d>=best)continue;
  if(avoid_departure&&d>ROBOT_R162_WAYPOINT_TOL_MM&&
     fabsf(wrap(atan2f(b-y,a-x)*DEG-avoid_heading))<40.0f)continue;
  /* A pose inside the planning buffer can join a clear grid cell using the
   * execution clearance on this first segment. */
  if(needs_connector){
   if(!plan_segment_clear(a,b,a,b)||!segment_clear(x,y,a,b))continue;
  }else if(!plan_segment_clear(x,y,a,b))continue;
  *start=c;best=d;found=1;
 }
 if(!found){s->reason=R162_BAD_POSE;return 0;}
 return 1U;
}

#if ROBOT_CONTINUOUS_COURSE
enum {PLAN_SEARCH,PLAN_SHORTEN};
typedef enum {DETOUR_WAIT,DETOUR_FOUND,DETOUR_FAILED} DetourResult;
static struct {
 float x,y,start_heading,best_cost;
 uint16_t exits,count,next,scan;
 uint8_t stage,used,best_count,best_gx,needs_connector;
 ArenaCell trial[ROBOT_R162_MAX_PATH];
} detour;

static void close_plan(void){
 Planner_SetOverlay(0,0);
 avoid_departure=0;
}

static uint8_t begin_plan(float x,float y,float heading){
 R162Snapshot *s=&r162_snapshot;
 ArenaCell start={0,0};
 detour.needs_connector=!Arena_DetourPlanSegmentClear(x,y,x,y);
 if(!find_plan_start(x,y,&start,detour.needs_connector)){close_plan();return 0U;}
 detour.exits=0;
 detour.best_count=0;
 detour.start_heading=heading;
 avoid_start=start;
 Planner_SetOverlay(cell_guard,segment_guard);
 for(uint8_t k=0;k<10U;k++){
  if(s->exit_blocked_mask&(1U<<k))continue;
  ArenaCell gate={25U+k,V53C_STAGE_CELL_Y};
  float gx=center_x(gate);
  if(Arena_IsFree(gate)&&Arena_DetourExitClear(gx,75.0f)&&
     hit_segment(gx,75.0f,gx,ROBOT_R164_EXIT_Y_MM))detour.exits|=(uint16_t)(1U<<k);
 }
 if(Planner_SearchBeginRow(start.x,start.y,25U,V53C_STAGE_CELL_Y,detour.exits)){
  detour.stage=PLAN_SEARCH;
  return 1U;
 }
 s->reason=s->exit_blocked_mask?R165_EXIT_NO_LANE:R162_NO_PATH;
 close_plan();
 return 0U;
}

static void start_shortening(uint8_t gx){
 detour.count=Planner_SearchPathTo(gx,V53C_STAGE_CELL_Y,route_nodes,GRID_N);
 if(!detour.count)return;
 detour.next=detour.used=0;
 /* Keep the verified connector to the first grid cell when starting inside
  * the wider planning buffer. The rest of the route uses the planning margin. */
 detour.scan=detour.needs_connector?0U:detour.count-1U;
 detour.x=r162_snapshot.plan_x;detour.y=r162_snapshot.plan_y;
 detour.stage=PLAN_SHORTEN;
}

static void score_exit(void){
 R162Snapshot *s=&r162_snapshot;
 /* Express turning time in equivalent millimetres at cruise speed.
  * All gates have the same straight apron length after staging. */
 const float mm_per_rad=500.0f*ROBOT_WHEEL_BASE_M*ROBOT_COURSE_CRUISE_RPM/ROBOT_R162_REPLAN_RPM;
 float x=s->plan_x,y=s->plan_y,heading=detour.start_heading;
 float length=0.0f,turn_deg=0.0f;
 for(uint8_t k=0;k<detour.used;k++){
  const float a=center_x(detour.trial[k]),b=center_y(detour.trial[k]);
  const float leg=distance(x,y,a,b);
  if(leg<=ROBOT_R162_WAYPOINT_TOL_MM)continue;
  const float direction=atan2f(b-y,a-x)*DEG;
  const float turn=fabsf(wrap(direction-heading));
  if(turn>=ROBOT_MOTION_TURN_MIN_DEG){turn_deg+=turn;heading=direction;}
  length+=leg;
  x=a;y=b;
 }
 turn_deg+=fabsf(wrap(-90.0f-heading));
 const float cost=length+mm_per_rad*(turn_deg*RAD);
 const uint8_t gx=detour.trial[detour.used-1U].x;
 if(!detour.best_count||cost<detour.best_cost){
  memcpy(s->path,detour.trial,detour.used*sizeof(ArenaCell));
  detour.best_cost=cost;
  detour.best_count=detour.used;
  detour.best_gx=gx;
 }
}

static DetourResult step_plan(void){
 R162Snapshot *s=&r162_snapshot;
 if(detour.stage==PLAN_SEARCH){
  const PlannerSearchResult result=detour.exits?Planner_SearchStep(2U):PLANNER_SEARCH_EXHAUSTED;
  if(result==PLANNER_SEARCH_GOAL){
   const uint8_t gx=Planner_SearchGoalX();
   detour.exits&=(uint16_t)~(1U<<(gx-25U));
   start_shortening(gx);
  }
  if(result!=PLANNER_SEARCH_EXHAUSTED)return DETOUR_WAIT;

  close_plan();
  if(detour.best_count){
   s->path_count=detour.best_count;
   s->exit_goal_x=center_x((ArenaCell){detour.best_gx,V53C_STAGE_CELL_Y});
   s->reason=R162_OK;
   return DETOUR_FOUND;
  }
  s->reason=s->exit_blocked_mask?R165_EXIT_NO_LANE:R162_NO_PATH;
  return DETOUR_FAILED;
 }
 /* Check a bounded number of potential shortcuts per loop. */
 for(uint8_t budget=0;budget<4U;budget++){
  uint16_t n=route_nodes[detour.scan];
  ArenaCell p={n%GRID_W,n/GRID_W};
  float a=center_x(p),b=center_y(p);
  float dx=a-detour.x,dy=b-detour.y,len2=dx*dx+dy*dy;
  const uint8_t connector=detour.needs_connector&&detour.used==0U;
  if(len2<=ROBOT_R162_MAX_LEG_MM*ROBOT_R162_MAX_LEG_MM&&
     (connector?segment_clear(detour.x,detour.y,a,b):plan_segment_clear(detour.x,detour.y,a,b))&&
     (detour.used||!avoid_departure||len2<=ROBOT_R162_WAYPOINT_TOL_MM*ROBOT_R162_WAYPOINT_TOL_MM||
      fabsf(wrap(atan2f(dy,dx)*DEG-avoid_heading))>=40.0f)){
   detour.trial[detour.used++]=p;
   detour.next=detour.scan+1U;
   if(detour.next==detour.count){
    score_exit();
    break;
   }
   if(detour.used==ROBOT_R162_MAX_PATH)break;
   detour.x=a;detour.y=b;detour.scan=detour.count-1U;
  }else{
   if(detour.scan==detour.next)break;
   detour.scan--;
  }
  if(budget==3U)return DETOUR_WAIT;
 }
 detour.stage=PLAN_SEARCH;
 return DETOUR_WAIT;
}
uint8_t R162_Plan(float x,float y){
 if(!begin_plan(x,y,r162_snapshot.map_heading))return 0U;
 DetourResult result;
 do {result=step_plan();}while(result==DETOUR_WAIT);
 return result==DETOUR_FOUND;
}
#else
uint8_t R162_Plan(float x,float y){
 R162Snapshot *s=&r162_snapshot;
 ArenaCell start={0,0},goal={V53C_STAGE_CELL_X,V53C_STAGE_CELL_Y};
 if(!find_plan_start(x,y,&start,0U))return 0U;
 avoid_start=start;Planner_SetOverlay(cell_guard,segment_guard);
 uint8_t success=0;
 uint16_t tried=0;
 uint8_t attempts=s->anchored?10U:1U;
 for(uint8_t attempt=0;attempt<attempts;attempt++){
  int selected=-1;float score=100000.0f;
  // Keep the designated W8 whenever clear. Other columns are considered
  // only on a measured profile, and only inside the mapped exit aperture.
  if(attempt==0){
   int preferred=(int)RobotMath_RoundI16((R165_ExitTargetX()-1275.0f)/50.0f);
   if(preferred>=0&&preferred<10&&!(s->exit_blocked_mask&(1U<<preferred)))selected=preferred;
  }
  if(selected<0){
   for(int k=0;k<10;k++){
    if((tried|s->exit_blocked_mask)&(1U<<k))continue;
    float cx=1275.0f+50.0f*k;
    float d=distance(x,y,cx,75.0f);
    if(d<score){score=d;selected=k;}
   }
  }
  if(selected<0)break;
  tried|=(uint16_t)(1U<<selected);
  goal=(ArenaCell){(uint8_t)(25+selected),V53C_STAGE_CELL_Y};
  float gx=center_x(goal);
  if(!Arena_GatedSegmentClear(gx,75.0f,gx,ROBOT_R164_EXIT_Y_MM,ARENA_GATE_FINISH)||
     !hit_segment(gx,75.0f,gx,ROBOT_R164_EXIT_Y_MM))continue;
  if(RoutePlan_BuildLimited(&plan,start,goal,V53_HEAD_N,(uint16_t)ROBOT_R162_MAX_LEG_MM)!=V53_ROUTE_READY ||
     RoutePlan_Validate(&plan)!=V53_ROUTE_READY)continue;
  if(plan.waypoint_count>ROBOT_R162_MAX_PATH)continue;
  uint8_t good=1;
  for(uint16_t j=0;j<plan.waypoint_count;j++){
   ArenaCell p=plan.waypoints[j];
   float a=j?center_x(plan.waypoints[j-1]):x,b=j?center_y(plan.waypoints[j-1]):y;
   if(distance(a,b,center_x(p),center_y(p))>ROBOT_R162_MAX_LEG_MM||
      !segment_clear(a,b,center_x(p),center_y(p))){good=0;break;}
  }
  if(!good)continue;
  memcpy(s->path,plan.waypoints,plan.waypoint_count*sizeof(ArenaCell));
  s->path_count=(uint8_t)plan.waypoint_count;
  s->exit_goal_x=gx;s->reason=R162_OK;success=1;break;
 }
 if(!success)s->reason=s->exit_blocked_mask?R165_EXIT_NO_LANE:R162_NO_PATH;
 Planner_SetOverlay(0,0);avoid_departure=0;return success;
}
#endif

static uint8_t fresh(const R162Input *i,uint8_t k){
 return i->valid[k]&&i->stamp[k]&&(uint32_t)(i->now-i->stamp[k])<=ROBOT_R162_FRESH_MS;
}
static void observe(const R162Input *i){
 static const float f[3]={ROBOT_R162_LEFT_FORWARD_MM,ROBOT_R162_FRONT_FORWARD_MM,ROBOT_R162_RIGHT_FORWARD_MM};
 static const float l[3]={ROBOT_R162_LEFT_LEFT_MM,ROBOT_R162_FRONT_LEFT_MM,ROBOT_R162_RIGHT_LEFT_MM};
 static const float a[3]={ROBOT_R162_LEFT_ANGLE_DEG,ROBOT_R162_FRONT_ANGLE_DEG,ROBOT_R162_RIGHT_ANGLE_DEG};
 if(!pose_ok(i)||i->gyro_age>ROBOT_GYRO_MAX_AGE_MS)return;
 changed=0;
 for(uint8_t k=0;k<3;k++)if(fresh(i,k)&&i->stamp[k]!=candidates[k].stamp)changed=1;
 if(!changed)return;
 float h=i->heading_deg*RAD,c=cosf(h),s=sinf(h);
 for(uint8_t k=0;k<3;k++){
  Candidate *p=&candidates[k];
  if(!fresh(i,k)||i->stamp[k]==p->stamp)continue;
  uint32_t gap=i->stamp[k]-p->stamp;p->stamp=i->stamp[k];
  if(!i->mm[k]||i->mm[k]>ROBOT_R162_LOOKAHEAD_MM){p->count=0;continue;}
  float ox=i->x+f[k]*c-l[k]*s,oy=i->y+f[k]*s+l[k]*c;
  float ux=cosf(h+a[k]*RAD),uy=sinf(h+a[k]*RAD);
  float x=ox+i->mm[k]*ux,y=oy+i->mm[k]*uy;
#if ROBOT_CONTINUOUS_COURSE
  /* The contest block is in the right corner or the finish tile. */
  if(x<1180.0f||x>1820.0f||y< -20.0f||y>1220.0f){p->count=0;continue;}
#endif
  uint8_t known=Arena_PointNearKnown(x,y,ROBOT_R162_STATIC_MATCH_MM);
  if(r162_snapshot.anchored){
   float expected=Arena_KnownRayRange(ox,oy,ux,uy,ROBOT_R162_LOOKAHEAD_MM+75.0f);
   // A short return in front of a surveyed box can be a new block, even
   // when its endpoint is close to that surveyed block.
   if(expected>0&&i->mm[k]+45.0f<expected)known=0;
   else if(expected>0&&fabsf(expected-i->mm[k])<=45.0f)known=1;
   else if(expected>0&&i->mm[k]>expected+45.0f){p->count=0;continue;}
   else known=Arena_PointNearKnown(x,y,20.0f);
  }
  CandidateKind kind=known?CANDIDATE_STATIC:CANDIDATE_NEW;
#if ROBOT_CONTINUOUS_COURSE
  float bearing=i->heading_deg+a[k];
  if(!known){
   if(Arena_PointNearKnown(x,y,ROBOT_R162_STATIC_MATCH_MM)){
    kind=CANDIDATE_EDGE;
    EdgeObservation *e=&edge_observations[k];
    /* Keep the initial bearing of the edge return until this hypothesis
     * expires or the sensor sees a spatially different feature. */
    if(!related_edge(e,x,y,p->stamp))*e=(EdgeObservation){p->stamp,x,y,bearing};
   }
   if(i->mm[k]>ROBOT_R162_NEW_HIT_MAX_MM){p->count=0;continue;}
  }
#endif
  if(!p->count||kind!=p->kind||gap>ROBOT_R162_CONFIRM_GAP_MS||distance(x,y,p->x,p->y)>ROBOT_R162_HIT_AGREE_MM){
   p->count=1;p->kind=(uint8_t)kind;p->x=x;p->y=y;continue;
  }
  if(p->count<ROBOT_R162_CONFIRM_SAMPLES)p->count++;
  if(p->count<ROBOT_R162_CONFIRM_SAMPLES||kind!=CANDIDATE_NEW)continue;
#if ROBOT_CONTINUOUS_COURSE
  /* The contest has one random block. Edge returns need a new view
   * outside the static tolerance before accepting the first block. */
  if(r162_snapshot.hit_count||!distinct_view(x,y,bearing,p->stamp))continue;
#else
  uint8_t n=0;
  for(;n<r162_snapshot.hit_count;n++)
   if(distance(x,y,r162_snapshot.hits[n].x,r162_snapshot.hits[n].y)<=ROBOT_R162_HIT_AGREE_MM)break;
  if(n<r162_snapshot.hit_count)continue;
  if(n>=4U){if(k==1U)overflow=1;continue;}
#endif
  r162_snapshot.hits[r162_snapshot.hit_count++]=(R162Hit){x,y,k};
  if(!r162_snapshot.owns)r162_snapshot.state=R162_HIT;


 }
}
/* Keep raw telemetry untouched. Capture the measured W2 anchor only if the
 * newly completed fixed route repeats the reference logged during commissioning.
 * Test builds can exercise ideal coordinates without a measured profile. */
static uint8_t correct_pose(const R162Input *raw,R162Input *out){
 R162Snapshot *s=&r162_snapshot;*out=*raw;
 s->raw_x=raw->x;s->raw_y=raw->y;
#if ROBOT_CONTINUOUS_COURSE
 if(s->execute&&!R162_TransformAnchored(raw,out))return 0;
#elif R163_PROFILE_VERIFIED
 if(!s->anchor_checked){
  if(!pose_ok(raw))return 0;
  s->anchor_checked=1;
  s->anchor_raw_x=raw->x;s->anchor_raw_y=raw->y;s->anchor_raw_heading=raw->gyro_world_deg;
  if(distance(raw->x,raw->y,R163_RAW_W2_X_MM,R163_RAW_W2_Y_MM)>ROBOT_R163_W2_REPEAT_TOL_MM||
     fabsf(wrap(raw->gyro_world_deg-R163_RAW_W2_HEADING_DEG))>ROBOT_R163_W2_REPEAT_TOL_DEG||
     !isfinite(R163_PHYSICAL_PER_ENCODER)||R163_PHYSICAL_PER_ENCODER<0.4f||R163_PHYSICAL_PER_ENCODER>1.5f)return 0;
  if(!Arena_WorldSegmentClear(R163_W2_X_MM,R163_W2_Y_MM,R163_W2_X_MM,R163_W2_Y_MM))return 0;
  s->scale=R163_PHYSICAL_PER_ENCODER;s->anchored=1;
 }
 if(!R162_TransformAnchored(raw,out))return 0;
#else
 (void)raw;
#endif
 s->map_x=out->x;s->map_y=out->y;s->map_heading=out->gyro_world_deg;
 return 1;
}
uint8_t R162_RecoveryMotionClear(const R162Input *i,const MotionRuntime *m){
 if(!pose_ok(i)||!segment_clear(i->x,i->y,i->x,i->y))return 0;
 if(m->sensor_previous_state!=MOTION_READY&&m->sensor_previous_state!=MOTION_DONE&&
     m->kind==MOTION_FORWARD){
   const float remaining=fmaxf(0,m->target_mm-m->travel_mm)*r162_snapshot.scale;
   float h=(i->gyro_world_deg+(m->forward_heading-i->gyro_rad)*DEG)*RAD;
   if(!ROBOT_CONTINUOUS_COURSE&&i->mm[1]<remaining+ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM)return 0;
   return segment_clear(i->x,i->y,i->x+remaining*cosf(h),i->y+remaining*sinf(h));
 }
 return 1;
}
void R162_InvalidateRays(void){
 memset(candidates,0,sizeof(candidates));
#if ROBOT_CONTINUOUS_COURSE
 memset(edge_observations,0,sizeof(edge_observations));
#endif
 changed=0;clear_ms=0;last_extend_ms=0;
 /* Persistent confirmed hits, anchor, path and replan counters stay intact. */
}
void R162_RecoveryObserve(const R162Input *raw){
 /* Only real post-recovery rays, after gyro verification. Do not create
  * a W2 anchor while paused; observer never dispatches a motion. */
 if(run_id!=v53c1_snapshot.run_start_ms||v53c1_snapshot.current_segment<R162_FIRST_SEGMENT||
    v53c1_snapshot.state!=V53C1_RUNNING||raw->sw2||raw->ir)return;
 R162Input i=*raw;
 if(r162_snapshot.execute&&!R162_TransformAnchored(raw,&i))return;
 observe(&i);
}
void R162_RecoveryAdvanceClocks(uint32_t elapsed){
 if(phase_ms)phase_ms+=elapsed;
 if(still_ms)still_ms+=elapsed;
 clear_ms=0;last_extend_ms=0;
 /* Candidates were cleared at fault entry. Keep valid new stationary
  * measurements collected during post-recovery verification. */
#if R163_PROFILE_VERIFIED && !ROBOT_CONTINUOUS_COURSE
 if(gate_since)gate_since+=elapsed;
 memset(gate_stamp,0,sizeof(gate_stamp));memset(gate_count,0,sizeof(gate_count));
#endif
}
static float map_heading_offset(void){
#if ROBOT_CONTINUOUS_COURSE
 return 0.0f;
#else
 return wrap(R163_W2_HEADING_DEG-r162_snapshot.anchor_raw_heading);
#endif
}
uint8_t R162_TransformAnchored(const R162Input *raw,R162Input *out){
 const R162Snapshot *s=&r162_snapshot;
 if(!ROBOT_R162_EXECUTE_REPLAN||!s->anchored||!s->execute||!s->calibrated||!isfinite(raw->x)||!isfinite(raw->y)||!isfinite(raw->gyro_world_deg))return 0;
 *out=*raw;
 #if !ROBOT_CONTINUOUS_COURSE
 float delta=map_heading_offset(),c=cosf(delta*RAD),si=sinf(delta*RAD);
 float dx=(raw->x-s->anchor_raw_x)*s->scale,dy=(raw->y-s->anchor_raw_y)*s->scale;
 out->x=R163_W2_X_MM+c*dx-si*dy;out->y=R163_W2_Y_MM+si*dx+c*dy;
 out->heading_deg=raw->heading_deg+delta;out->gyro_world_deg=raw->gyro_world_deg+delta;
#endif
 return isfinite(out->x)&&isfinite(out->y);
}
float R165_ExitTargetX(void){
 float x=r162_snapshot.exit_goal_x;return x>=1275.0f&&x<=1725.0f?x:ROBOT_R164_EXIT_X_MM;
}
uint8_t R162_ExitStagingPose(float x,float y){
#if ROBOT_CONTINUOUS_COURSE
 return y>65.0f&&y<=ROBOT_R164_GATE_STAGE_MAX_Y_MM&&x>1265.0f&&x<1735.0f&&
    fabsf(x-R165_ExitTargetX())<=ROBOT_R164_GATE_X_TOL_MM;
#else
 return y>65.0f&&distance(x,y,R165_ExitTargetX(),75.0f)<=ROBOT_R162_WAYPOINT_TOL_MM;
#endif
}
uint8_t R162_ExitClear(float x,float y){
 /* Only the selected gate may use the straight exit apron. This also
  * validates the remaining corridor when a crossing resumes after a pause. */
 return fabsf(x-R165_ExitTargetX())<=ROBOT_R164_GATE_X_TOL_MM&&
    y>=ROBOT_R164_EXIT_MIN_Y_MM&&y<=100.0f&&
#if ROBOT_CONTINUOUS_COURSE
    Arena_DetourExitClear(x,y)&&
#else
    Arena_GatedSegmentClear(x,y,x,ROBOT_R164_EXIT_Y_MM,ARENA_GATE_FINISH)&&
#endif
    hit_segment(x,y,x,ROBOT_R164_EXIT_Y_MM);
}
/* Predict the *remaining* fixed command, not the entire nominal route. This
 * avoids unnecessary takeovers when a detected block is outside that corridor.
 * Dispatch phases are eligible as well (an obstacle may be present at W2). */
static uint8_t upcoming(const R162Input *i,const MotionRuntime *m,float *tx,float *ty){
 R162Snapshot *s=&r162_snapshot;
 if(s->owns&&s->path_index<s->path_count){
  *tx=center_x(s->path[s->path_index]);*ty=center_y(s->path[s->path_index]);return 1;
 }
#if ROBOT_CONTINUOUS_COURSE
 if(!s->owns&&m->path_active)return Continuous_Ahead(i,120.0f,tx,ty);
#endif
 float a,rem;
 if(m->kind==MOTION_FORWARD&&(m->state==MOTION_RUNNING||m->state==MOTION_HOLD)){
  a=i->gyro_world_deg*RAD;rem=fmaxf(0,m->target_mm-m->travel_mm)*s->scale;
 }else if(!s->owns&&(m->state==MOTION_DONE||m->state==MOTION_READY)&&
      (v53c1_snapshot.phase==1U||v53c1_snapshot.phase==4U)){
  uint8_t k=v53c1_snapshot.current_segment;
  if(k>=V53C1_MAX_SEGMENTS)return 0;
  a=(v53c1_snapshot.target_heading_deg[k]+(s->anchored?map_heading_offset():0.0f))*RAD;
  rem=v53c1_snapshot.target_distance_mm[k]*s->scale;
 }else return 0;
 if(!isfinite(rem)||rem<=0||rem>1800)return 0;
 *tx=i->x+cosf(a)*rem;*ty=i->y+sinf(a)*rem;return 1;
}
static void update_conflict(const R162Input *i,MotionRuntime *m){
 R162Snapshot *s=&r162_snapshot;
 float tx,ty;pending=0;s->zone=0;s->trigger=0;s->flow=1;
 if(!pose_ok(i)||!upcoming(i,m,&tx,&ty))return;
 // Confirmed obstacle map is persistent for this run.
 if(!hit_segment(i->x,i->y,tx,ty)){pending=1;s->trigger=2;s->zone=2;}
 /* The confirmed map drives replans. An unconfirmed ray can reduce
  * speed, but repeated reports of the same block do not create a new map. */
 if(!ROBOT_CONTINUOUS_COURSE||!s->owns){
  for(uint8_t k=0;k<3;k++){
   Candidate *p=&candidates[k];
   if(!fresh(i,k)||!p->count||p->stamp!=i->stamp[k])continue;
   if(p->kind!=CANDIDATE_STATIC&&candidate_conflict(i->x,i->y,tx,ty,p->x,p->y)){
    if(!ROBOT_CONTINUOUS_COURSE&&p->count>=ROBOT_R162_CONFIRM_SAMPLES){
     pending=1;s->trigger=2;s->zone=2;
    }else if(!s->zone&&(p->count<ROBOT_R162_CONFIRM_SAMPLES||
                         (ROBOT_CONTINUOUS_COURSE&&!s->hit_count))){s->trigger=2;s->zone=1;}
   }else if(k!=1U&&p->kind!=CANDIDATE_STATIC&&!s->zone)s->flow=2;
  }
 }
 // Known box is not painted twice; only act if the predicted physical
 // corridor crosses the surveyed geometry and the front measurement agrees.
 if(((fresh(i,1)&&candidates[1].kind==CANDIDATE_STATIC&&candidates[1].count)||s->anchored)&&
    !m->path_active&&!Arena_WorldSegmentClear(i->x,i->y,tx,ty)){
  if(s->anchored||candidates[1].count>=ROBOT_R162_CONFIRM_SAMPLES){pending=1;s->trigger=1;s->zone=2;}
  else if(!s->zone){s->trigger=1;s->zone=1;}
 }
 if(i->nav==NAV_HOLD){
  s->zone=3;
  if(fresh(i,1)&&i->mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM&&
     candidates[1].stamp==i->stamp[1]&&candidates[1].count>=ROBOT_R162_CONFIRM_SAMPLES&&
     !ROBOT_CONTINUOUS_COURSE){pending=1;s->trigger=3;}
 }
 if(pending)s->flow=4;else if(s->zone==1)s->flow=3;else if(s->zone==3)s->flow=5;
}
static void enter(uint8_t state,const R162Input *i){
 r162_snapshot.state=state;phase_ms=i->now;clear_ms=0;clearance_mode=0;
 still_ms=i->now;still_l=i->left;still_r=i->right;
}
static uint8_t still(const R162Input *i,MotionRuntime *m){
 if(i->left!=still_l||i->right!=still_r){still_ms=i->now;still_l=i->left;still_r=i->right;}
 return i->now-still_ms>=ROBOT_R162_STILL_MS && (m->state==MOTION_ABORT || (
  fabsf(m->measured_left_rpm)<=ROBOT_MOTION_SETTLE_MAX_RPM &&
  fabsf(m->measured_right_rpm)<=ROBOT_MOTION_SETTLE_MAX_RPM));
}
static void side_point(const R162Input *i,uint8_t k,float *x,float *y){
 float f=k==0?ROBOT_R162_LEFT_FORWARD_MM:ROBOT_R162_RIGHT_FORWARD_MM;
 float l=k==0?ROBOT_R162_LEFT_LEFT_MM:ROBOT_R162_RIGHT_LEFT_MM;
 float a=(k==0?ROBOT_R162_LEFT_ANGLE_DEG:ROBOT_R162_RIGHT_ANGLE_DEG)*RAD;
 *x=f+(float)i->mm[k]*cosf(a);
 *y=l+(float)i->mm[k]*sinf(a);
}
uint8_t R165_SideClear(const R162Input *i,uint8_t k){
 if(k!=0U&&k!=2U)return 0;
 /* Keep actual nearby evidence when a later return is rejected. */
 if(!i->stamp[k])return 1U;
 float x,y;side_point(i,k,&x,&y);
 const float r=ARENA_ROBOT_RADIUS_MM+ARENA_FIXED_MARGIN_MM+5.0f;
 return i->mm[k]>ROBOT_V51_FRONT_HARD_STOP_MM&&x*x+y*y>r*r;
}
uint8_t R165_SidesClear(const R162Input *i){return R165_SideClear(i,0)&&R165_SideClear(i,2);}
static uint8_t can_move(const R162Input *i){
#if ROBOT_CONTINUOUS_COURSE
 return pose_ok(i)&&!i->sw2&&!i->ir&&i->nav!=NAV_HOLD;
#else
 if(!pose_ok(i)||i->sw2||i->ir||i->nav!=NAV_GO)return 0;
 return R165_SidesClear(i)&&
 (!fresh(i,1)||i->mm[1]>ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM);
#endif
}
static float local_forward_step(const R162Input *i,float remaining){
 float step=fminf(remaining,ROBOT_R164_LOCAL_STEP_MM);
#if ROBOT_CONTINUOUS_COURSE
 (void)i;
#else
 if(fresh(i,1))
  step=fminf(step,(float)i->mm[1]-ROBOT_FRONT_STOP_MM-ROBOT_V51_FRONT_RELEASE_MARGIN_MM-ROBOT_R164_LOCAL_EXTRA_MM);
#endif
 return step;
}
static float detour_forward_cap(const R162Input *i){
#if ROBOT_CONTINUOUS_COURSE
 const float fast_front_mm=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM+
                           ROBOT_R164_LOCAL_EXTRA_MM+ROBOT_R162_FAST_PREFIX_MM;
 if(i->nav==NAV_GO&&(!fresh(i,1)||i->mm[1]>=fast_front_mm)&&
    (!fresh(i,0)||i->mm[0]>ROBOT_R167_SIDE_NEAR_MM)&&
    (!fresh(i,2)||i->mm[2]>ROBOT_R167_SIDE_NEAR_MM))return ROBOT_COURSE_CRUISE_RPM;
 return fminf(ROBOT_R162_REPLAN_RPM,ROBOT_COURSE_CRUISE_RPM);
#else
 (void)i;return ROBOT_R162_REPLAN_RPM;
#endif
}
static uint8_t max_replans(void){return ROBOT_R162_MAX_REPLANS+(r162_snapshot.exit_blocked_mask?ROBOT_R165_MAX_EXIT_REPLANS:0U);}
static uint8_t fail(const R162Input *i,MotionRuntime *m,uint8_t reason){
 R162Snapshot *s=&r162_snapshot;
#if ROBOT_CONTINUOUS_COURSE
 if(s->state==R162_PLANNING)close_plan();
#endif
 s->state=R162_BLOCKED;s->reason=reason;s->flow=5;
 if(m->state!=MOTION_ABORT)MotionRuntime_SensorFault(m,MOTION_REPLAN_FAILED,i->now,i->gyro_rad,i->left,i->right);
 m->speed_cap_rpm=0;
 v53c1_snapshot.state=V53C1_ABORT;v53c1_snapshot.reason=V53C1_DYNAMIC_STOP;
 v53c1_snapshot.failed_segment_one_based=v53c1_snapshot.current_segment+1U;
 v53c1_snapshot.failure_motion_kind=m->kind;v53c1_snapshot.failure_motion_reason=m->reason;
 v53c1_snapshot.failure_travel_mm=m->travel_mm;v53c1_snapshot.failure_turn_deg=m->actual_deg;
 v53c1_snapshot.run_stop_ms=i->now;v53c1_snapshot.run_elapsed_ms=i->now-v53c1_snapshot.run_start_ms;
 v53c1_snapshot.phase=0;return 1;
}
static uint8_t pause(const R162Input *i,MotionRuntime *m){
 if(m->state==MOTION_RUNNING||m->state==MOTION_HOLD){
  if(!MotionRuntime_PauseForReplan(m,i->now,i->gyro_rad,i->left,i->right))return 0;
 }else if((m->state!=MOTION_DONE&&m->state!=MOTION_READY)||!m->armed)return 0;
 r162_snapshot.owns=1; r162_snapshot.replans++;r162_snapshot.pivot_active=r162_snapshot.pivot_permit=0;
 
 pending=0;was_hold=(i->nav==NAV_HOLD); corrections=0;
 m->speed_cap_rpm=ROBOT_R162_REPLAN_RPM;enter(R162_STOPPING,i);return 1;
}
static uint8_t next_leg_clear(const R162Input *i){
 const R162Snapshot *s=&r162_snapshot;
 if(s->path_index+1U>=s->path_count)return 1;
 ArenaCell next=s->path[s->path_index+1U];
 return segment_clear(i->x,i->y,center_x(next),center_y(next));
}
uint8_t R162_RecoveryTryReplan(const R162Input *raw,MotionRuntime *m){
#if ROBOT_R162_EXECUTE_REPLAN
 R162Snapshot *s=&r162_snapshot;R162Input i;
 /* Never resume an unsafe old forward command merely to run the planner.
  * Only a verified, anchored map can transfer ownership while stationary. */
 if(v53c1_snapshot.state!=V53C1_RUNNING||
    v53c1_snapshot.current_segment<R162_FIRST_SEGMENT||
    !s->execute||!s->calibrated||!s->anchored||
    m->state!=MOTION_RECOVERY||!m->armed||
    !R162_TransformAnchored(raw,&i)||!pose_ok(&i)||i.sw2||i.ir||
    i.gyro_age>ROBOT_GYRO_MAX_AGE_MS||
    (!ROBOT_CONTINUOUS_COURSE&&(!R165_SidesClear(&i)||!fresh(&i,1)||i.mm[1]<=ROBOT_V51_FRONT_HARD_STOP_MM))||
    !segment_clear(i.x,i.y,i.x,i.y)||overflow||s->replans>=max_replans())return 0U;
 float tx,ty;
#if ROBOT_CONTINUOUS_COURSE
 if(m->path_active){
   if(!Continuous_Ahead(&i,120.0f,&tx,&ty))return 0U;
 }else
#endif
 if(m->sensor_previous_state==MOTION_RUNNING||m->sensor_previous_state==MOTION_HOLD){
   if(m->kind!=MOTION_FORWARD)return 0U;
   float rem=fmaxf(0,m->target_mm-m->travel_mm)*s->scale;
   float h=(i.gyro_world_deg+(m->forward_heading-i.gyro_rad)*DEG)*RAD;
   tx=i.x+rem*cosf(h);ty=i.y+rem*sinf(h);
 }else if(m->sensor_previous_state==MOTION_DONE||m->sensor_previous_state==MOTION_READY){
   if(s->owns&&s->path_index<s->path_count){
     tx=center_x(s->path[s->path_index]);ty=center_y(s->path[s->path_index]);
   }else if(!s->owns&&(v53c1_snapshot.phase==1U||v53c1_snapshot.phase==4U)&&
             v53c1_snapshot.current_segment<V53C1_MAX_SEGMENTS){
     uint8_t k=v53c1_snapshot.current_segment;
     float h=(v53c1_snapshot.target_heading_deg[k]+map_heading_offset())*RAD;
     float rem=v53c1_snapshot.target_distance_mm[k]*s->scale;
     tx=i.x+rem*cosf(h);ty=i.y+rem*sinf(h);
   }else return 0U;
 }else return 0U;
 uint8_t blocked=!hit_segment(i.x,i.y,tx,ty);
 if(!m->path_active&&!Arena_WorldSegmentClear(i.x,i.y,tx,ty))blocked=1U;
 if(i.mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM&&
    candidates[1].stamp==i.stamp[1]&&candidates[1].count>=ROBOT_R162_CONFIRM_SAMPLES&&
    !ROBOT_CONTINUOUS_COURSE)blocked=1U;
 if(!blocked)return 0U;
 /* ResumeSensor only restores state and timers, never PWM. pause() takes
  * ownership immediately in SAME call and puts runtime in DONE/STOPPING. */
 if(!MotionRuntime_ResumeSensor(m,i.now,i.gyro_rad,i.left,i.right))return 0U;
 if(!pause(&i,m)){
   MotionRuntime_SensorFault(m,MOTION_REPLAN_FAILED,i.now,i.gyro_rad,i.left,i.right);
   return 0U;
 }
 return 1U;
#else
 (void)raw;(void)m;return 0U;
#endif
}
uint8_t R162_ReturnToStaging(const R162Input *raw,MotionRuntime *m){
 R162Input i;R162Snapshot *s=&r162_snapshot;
 if(v53c1_snapshot.state!=V53C1_STAGING_REACHED||!R162_TransformAnchored(raw,&i)||
    !pose_ok(&i)||i.sw2||i.ir||!m->armed||m->state!=MOTION_DONE||
    s->replans>=max_replans()||!segment_clear(i.x,i.y,i.x,i.y))return 0;
 s->owns=1;s->replans++;s->pivot_active=s->pivot_permit=0;pending=0;corrections=0;
 m->speed_cap_rpm=ROBOT_R162_REPLAN_RPM;v53c1_snapshot.state=V53C1_RUNNING;
 v53c1_snapshot.run_stop_ms=0;enter(R162_STOPPING,&i);return 1;
}
uint8_t R165_AlternateExit(const R162Input *raw,MotionRuntime *m){
 R162Input i;R162Snapshot *s=&r162_snapshot;
 if(v53c1_snapshot.state!=V53C1_EXITING&&v53c1_snapshot.state!=V53C1_STAGING_REACHED)return 0;
 if(!R162_TransformAnchored(raw,&i)||!pose_ok(&i)||i.sw2||i.ir||!m->armed||
    i.y<=65.0f||s->exit_replans>=ROBOT_R165_MAX_EXIT_REPLANS||
    !segment_clear(i.x,i.y,i.x,i.y))return 0;
 if(m->state==MOTION_HOLD&&m->kind==MOTION_FORWARD){
  if(!MotionRuntime_PauseForReplan(m,i.now,i.gyro_rad,i.left,i.right))return 0;
 }else if(m->state!=MOTION_DONE&&m->state!=MOTION_READY)return 0;
 int k=(int)RobotMath_RoundI16((R165_ExitTargetX()-1275.0f)/50.0f);
 for(int n=k-2;n<=k+2;n++)if(n>=0&&n<10)s->exit_blocked_mask|=(uint16_t)(1U<<n);
 // Record the close rays before planning when possible. Outside-map
 // uncertainty is represented by the blocked lane mask, not free cells.
 observe(&i);
 s->exit_replans++;s->replans++;s->owns=1;s->flow=4;
 s->pivot_active=s->pivot_permit=0;pending=0;corrections=0;was_hold=1;
 m->speed_cap_rpm=ROBOT_R162_REPLAN_RPM;v53c1_snapshot.state=V53C1_RUNNING;
 v53c1_snapshot.phase=0;v53c1_snapshot.run_stop_ms=0;enter(R162_STOPPING,&i);return 1;
}
#if !ROBOT_CONTINUOUS_COURSE
static uint8_t pivot_disk_clear(const R162Input *i){
 /* Verify the swept disk on the map and against measured nearby returns.
  * A missing ray supplies no point to project into the disk. */
 if(!r162_snapshot.anchored||!r162_snapshot.owns||!r162_snapshot.execute||
    !pose_ok(i)||i->sw2||i->ir||
    !segment_clear(i->x,i->y,i->x,i->y))return 0;
 static const float f[3]={ROBOT_R162_LEFT_FORWARD_MM,ROBOT_R162_FRONT_FORWARD_MM,ROBOT_R162_RIGHT_FORWARD_MM};
 static const float l[3]={ROBOT_R162_LEFT_LEFT_MM,ROBOT_R162_FRONT_LEFT_MM,ROBOT_R162_RIGHT_LEFT_MM};
 static const float a[3]={ROBOT_R162_LEFT_ANGLE_DEG,ROBOT_R162_FRONT_ANGLE_DEG,ROBOT_R162_RIGHT_ANGLE_DEG};
 const float r=ARENA_ROBOT_RADIUS_MM+ARENA_FIXED_MARGIN_MM+5.0f;
 for(uint8_t k=0;k<3;k++){
  if(!i->stamp[k])continue;
  if(i->mm[k]<=ROBOT_V51_FRONT_HARD_STOP_MM)return 0;
  float x=f[k]+i->mm[k]*cosf(a[k]*RAD),y=l[k]+i->mm[k]*sinf(a[k]*RAD);
  if(x*x+y*y<=r*r)return 0;
 }
 return 1;
}
static uint8_t pivot_clear_world(const R162Input *i){
 return i->nav==NAV_HOLD&&fresh(i,1)&&i->mm[1]>ROBOT_V51_FRONT_HARD_STOP_MM&&
  i->mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM&&pivot_disk_clear(i);
}
uint8_t R162_PivotFootprintSafe(const R162Input *raw){
 R162Input i;return r162_snapshot.pivot_active&&R162_TransformAnchored(raw,&i)&&pivot_disk_clear(&i);
}
uint8_t R162_CanPivotWhileHeld(const R162Input *raw){
 R162Input i;
 return (r162_snapshot.pivot_active||r162_snapshot.pivot_permit)&&
  R162_TransformAnchored(raw,&i)&&pivot_clear_world(&i);
}
#endif
uint8_t R162_Update(const R162Input *raw,MotionRuntime *m,uint8_t (*turn)(float),uint8_t (*forward)(float,float)){
 if(ROBOT_CONTINUOUS_COURSE&&!ROBOT_COURSE_ASTAR)return 0U;
 R162Snapshot *s=&r162_snapshot;R162Input corrected;
 const R162Input *i=&corrected;
 if(v53c1_snapshot.state!=V53C1_RUNNING){
#if ROBOT_CONTINUOUS_COURSE
  if(s->state==R162_PLANNING){close_plan();s->state=R162_BLOCKED;s->reason=R162_RUNTIME;}
#else
  if(!s->execute&&pending&&v53c1_snapshot.state==V53C1_ABORT&&!raw->sw2&&!raw->ir&&correct_pose(raw,&corrected)&&pose_ok(i)){
   if(!preview_pending){preview_pending=1;still_ms=i->now;still_l=i->left;still_r=i->right;}
   if(still(i,m)){pending=0;preview_pending=0;s->state=R162_Plan(i->x,i->y)?R162_PREVIEW:R162_HIT;}
  }
 #endif
  return s->owns;
 }
 if(v53c1_snapshot.run_start_ms!=run_id){R162_Init();run_id=v53c1_snapshot.run_start_ms;}
 if(v53c1_snapshot.current_segment<R162_FIRST_SEGMENT&&!s->owns)return 0;
#if ROBOT_CONTINUOUS_COURSE
 /* The normal gate controller owns line crossing. Grid A* stays on field. */
 if(!s->owns&&m->path_active&&raw->y<=65.0f)return 0;
#endif
 if(s->state==R162_IDLE)s->state=R162_OBSERVING;
 if(!correct_pose(raw,&corrected)){
  if(ROBOT_R162_EXECUTE_REPLAN&&s->execute){s->owns=1;return fail(raw,m,R163_W2_MISMATCH);}
  return 0;
 }
 v53c1_snapshot.run_elapsed_ms=i->now-v53c1_snapshot.run_start_ms;
 uint8_t forward_active=m->kind==MOTION_FORWARD&&(m->state==MOTION_RUNNING||m->state==MOTION_HOLD);
 uint8_t dispatch=!s->owns&&(m->state==MOTION_DONE||m->state==MOTION_READY)&&
    (v53c1_snapshot.phase==1U||v53c1_snapshot.phase==4U);
 changed=0;
 if(s->state!=R162_PLANNING&&!i->sw2&&!i->ir&&
    !(m->kind==MOTION_TURN&&(m->state==MOTION_RUNNING||m->state==MOTION_HOLD)))observe(i);
#if R163_PROFILE_VERIFIED && !ROBOT_CONTINUOUS_COURSE
 // A bounded stationary scan at the W2 handoff (not a motor command).
 // Continue the fixed route on partial side data; dynamic commands still
 // require fresh data on all three sensors.
 if(s->execute&&!gate_done){
  if(i->sw2||i->ir||m->state==MOTION_ABORT){s->owns=1;return fail(i,m,i->sw2?R162_SW2:i->ir?R162_IR:R162_RUNTIME);}
  if(!gate_since)gate_since=i->now;
  s->state=R163_W2_SCAN;
  for(uint8_t k=0;k<3;k++)if(fresh(i,k)&&i->stamp[k]!=gate_stamp[k]){
   gate_stamp[k]=i->stamp[k];if(gate_count[k]<3)gate_count[k]++;
  }
  if((gate_count[0]<3||gate_count[1]<3||gate_count[2]<3)&&i->now-gate_since<700U)return 1;
  gate_done=1;s->state=R162_OBSERVING;changed=1;
 }
#endif
 // For active motion check the candidate corridor on each distinct sample or
 // new command. Never run A* while a motor command is active.
 if((forward_active||dispatch)&&(changed||seen_motion!=m->since_ms||
      (i->nav==NAV_HOLD&&s->zone!=3U)||(i->nav!=NAV_HOLD&&s->zone==3U)||
      (s->zone==1U&&!fresh(i,0)&&!fresh(i,1)&&!fresh(i,2)))){
  seen_motion=m->since_ms;update_conflict(i,m);
 }
 /* Verified execution is a compile-time choice; eliminate unreachable motor
  * dispatch code from the uncalibrated firmware, retaining observer/A* preview. */
 if(!ROBOT_R162_EXECUTE_REPLAN||!s->execute){
  if(overflow)s->reason=R162_CAPACITY;
  else if(s->state!=R162_PREVIEW)s->reason=R163_CAL_REQUIRED;
  return 0;
 }
 if(s->owns){
  if(i->sw2)return fail(i,m,R162_SW2);
  if(i->ir)return fail(i,m,R162_IR);
  if(m->state==MOTION_ABORT)return fail(i,m,R162_RUNTIME);
  if(!i->gyro_ok)return fail(i,m,R162_SENSOR);
  if(!pose_ok(i))return fail(i,m,R162_BAD_POSE);
  if(changed&&!Arena_WorldSegmentClear(i->x,i->y,i->x,i->y))return fail(i,m,R163_POSE_MAP);
#if !ROBOT_CONTINUOUS_COURSE
  if((m->state==MOTION_RUNNING||m->state==MOTION_HOLD)&&!R165_SidesClear(i))
   return fail(i,m,R163_SIDE_BLOCKED);
#endif
 }else if(!pose_ok(i)){
  s->owns=1;return fail(i,m,R162_BAD_POSE);
 }
 if(!s->owns&&s->anchored&&(changed||dispatch)&&!Arena_WorldSegmentClear(i->x,i->y,i->x,i->y)){
  s->owns=1;return fail(i,m,R163_POSE_MAP);
 }
 if(!s->owns)m->speed_cap_rpm=(forward_active&&s->zone==1)?ROBOT_R163_CAUTION_RPM:0.0f;
 if((forward_active||dispatch)&&(pending||overflow)&&!i->sw2&&!i->ir){
  if(overflow||s->replans>=max_replans()){s->owns=1;return fail(i,m,R162_CAPACITY);}
  if(pause(i,m))return 1;
 }
 if(!s->owns)return 0;
 if(s->state==R162_STOPPING){
  if(i->now-phase_ms>2000U)return fail(i,m,R162_TIMEOUT);
  if(!still(i,m))return 1;
  avoid_departure=(uint8_t)(short_advance||(i->nav==NAV_HOLD&&fresh(i,1)&&i->mm[1]>ROBOT_V51_FRONT_HARD_STOP_MM&&
       i->mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM));
  short_advance=0;
  avoid_heading=i->gyro_world_deg;
#if ROBOT_CONTINUOUS_COURSE
  if(!begin_plan(i->x,i->y,i->gyro_world_deg))return fail(i,m,s->reason);
  enter(R162_PLANNING,i);
#else
  if(!R162_Plan(i->x,i->y)){avoid_departure=0;return fail(i,m,s->reason);}
  pending=0;s->zone=0;enter(R162_PLAN_READY,i);
#endif
  return 1;
 }
#if ROBOT_CONTINUOUS_COURSE
 if(s->state==R162_PLANNING){
  if(distance(i->x,i->y,s->plan_x,s->plan_y)>ROBOT_R162_WAYPOINT_TOL_MM)
   return fail(i,m,R162_TRACKING);
  DetourResult result=step_plan();
  if(result==DETOUR_FAILED)return fail(i,m,s->reason);
  if(result==DETOUR_FOUND){pending=0;s->zone=0;enter(R162_PLAN_READY,i);}
  return 1;
 }
#endif
 if(s->state==R162_FORWARD_WAIT&&m->kind==MOTION_FORWARD)
  m->speed_cap_rpm=detour_forward_cap(i);
 if(s->state==R162_FORWARD_WAIT&&m->state==MOTION_RUNNING&&m->kind==MOTION_FORWARD&&
    !pending&&!overflow&&i->now-last_extend_ms>=ROBOT_MOTION_PERIOD_MS&&
    s->path_index<s->path_count&&can_move(i)){
  last_extend_ms=i->now;
  ArenaCell p=s->path[s->path_index];float x=center_x(p),y=center_y(p),rem=distance(i->x,i->y,x,y);
  float direction=atan2f(y-i->y,x-i->x)*DEG;
  float commanded=i->gyro_world_deg+(m->forward_heading-i->gyro_rad)*DEG;
  float step=local_forward_step(i,rem);
  float cumulative=m->travel_mm+step/s->scale;
  if(rem>ROBOT_R162_WAYPOINT_TOL_MM&&step>0&&fabsf(wrap(direction-commanded))<3.0f&&
     cumulative>m->target_mm+ROBOT_R165_EXTEND_MIN_MM/s->scale){
    float a=i->x+(x-i->x)*step/rem,b=i->y+(y-i->y)*step/rem;
    if(segment_clear(i->x,i->y,a,b)&&MotionRuntime_ExtendForward(m,cumulative)){
     step_target_x=a;step_target_y=b;s->local_target_x=a;s->local_target_y=b;s->rolling_extensions++;
    }
  }
 }
 if(s->state==R162_TURN_WAIT||s->state==R162_FORWARD_WAIT){
  if(m->state==MOTION_DONE){
   s->pivot_active=0;s->pivot_permit=0;
   if(m->reason!=MOTION_REACHED)return fail(i,m,R162_RUNTIME);
   enter(s->state==R162_TURN_WAIT?R162_TURN_SETTLE:R162_FORWARD_SETTLE,i);
  }return 1;
 }
 if(s->state==R162_TURN_SETTLE||s->state==R162_FORWARD_SETTLE){
  if(i->now-phase_ms>2000U)return fail(i,m,R162_TIMEOUT);
  if(!still(i,m))return 1;
  if(s->state==R162_FORWARD_SETTLE){
   s->last_leg_index=s->path_index+1U;s->last_leg_serial=s->plan_serial;s->local_step_serial++;
   s->last_target_mm=m->target_mm*s->scale;s->last_actual_mm=m->travel_mm*s->scale;
   s->last_left=m->ticks_left;s->last_right=m->ticks_right;
   s->last_pose_error=distance(i->x,i->y,step_target_x,step_target_y);
   if(s->last_pose_error>ROBOT_R162_WAYPOINT_TOL_MM)return fail(i,m,R162_TRACKING);
   corrections=0;
   enter(R162_PLAN_READY,i);
  }else {
   s->last_target_deg=m->target_deg;s->last_actual_deg=m->actual_deg;
   enter(R162_FORWARD_READY,i);
  }
  return 1;
 }
 if(s->state!=R162_PLAN_READY&&s->state!=R162_FORWARD_READY)return fail(i,m,R162_RUNTIME);
 while(s->path_index<s->path_count){
  ArenaCell p=s->path[s->path_index];
  if(distance(i->x,i->y,center_x(p),center_y(p))>ROBOT_R162_WAYPOINT_TOL_MM||!next_leg_clear(i))break;
  s->path_index++;
 }
 uint8_t gate_ready=0U;
#if ROBOT_CONTINUOUS_COURSE
 /* A stopped robot at the last waypoint can use the verified exit corridor.
  * Its start disk and full straight crossing are checked with gate geometry. */
 if(s->path_count&&s->path_index+1U>=s->path_count&&
     (m->state==MOTION_DONE||m->state==MOTION_READY)&&
     R162_ExitStagingPose(i->x,i->y)&&R162_ExitClear(i->x,i->y)){
  s->path_index=s->path_count;gate_ready=1U;
 }
#endif
 if(s->path_index>=s->path_count){
  if(!gate_ready&&!segment_clear(i->x,i->y,i->x,i->y))return fail(i,m,R162_UNSAFE);
  s->state=R162_REACHED;s->reason=R162_OK;s->zone=0;s->flow=6;m->speed_cap_rpm=0;v53c1_snapshot.state=V53C1_STAGING_REACHED;
  v53c1_snapshot.phase=0;v53c1_snapshot.run_stop_ms=i->now;
  return 1;
 }
 if(i->now-phase_ms>R162_WAIT_MS){
#if !ROBOT_CONTINUOUS_COURSE
  if(i->nav==NAV_HOLD||(fresh(i,1)&&i->mm[1]<=ROBOT_FRONT_STOP_MM+ROBOT_V51_FRONT_RELEASE_MARGIN_MM))
   return fail(i,m,R163_FRONT_BLOCKED);
  if(!R165_SideClear(i,0)||!R165_SideClear(i,2))return fail(i,m,R163_SIDE_BLOCKED);
#endif
  return fail(i,m,R162_TIMEOUT);
 }
 if(i->nav==NAV_HOLD)was_hold=1;
 ArenaCell p=s->path[s->path_index];
 float x=center_x(p),y=center_y(p);
 if(!segment_clear(i->x,i->y,x,y)){
  if(!segment_clear(i->x,i->y,i->x,i->y))return fail(i,m,R162_UNSAFE);
  if(s->replans>=max_replans())return fail(i,m,R162_CAPACITY);
  s->replans++;pending=0;corrections=0;enter(R162_STOPPING,i);return 1;
 }
 float error=wrap(atan2f(y-i->y,x-i->x)*DEG-i->gyro_world_deg);
 const uint8_t turning=fabsf(error)>=ROBOT_MOTION_TURN_MIN_DEG;
#if ROBOT_CONTINUOUS_COURSE
 const uint8_t pivot=0U,verified_turn=0U;
#else
 uint8_t pivot=(fabsf(error)>=25.0f&&pivot_clear_world(i));
 uint8_t verified_turn=pivot;
#endif
 if(!can_move(i)&&!pivot){clear_ms=0;clearance_mode=0;return 1;}
 if(clearance_mode!=(pivot?2U:1U)){clear_ms=0;clearance_mode=pivot?2U:1U;}
 if(!clear_ms)clear_ms=i->now;
 if(i->now-clear_ms<(pivot?300U:(was_hold?ROBOT_V51_CLEAR_CONFIRM_MS:300U)))return 1;
 if(turning){
  if(corrections>=3U)return fail(i,m,R162_TRACKING);
  s->pivot_permit=pivot;m->speed_cap_rpm=pivot?ROBOT_MOTION_CAUTION_RPM:ROBOT_R162_REPLAN_RPM;
  if(turn(error)){s->pivot_active=verified_turn;corrections++;enter(R162_TURN_WAIT,i);if(!pivot)was_hold=0;}
  s->pivot_permit=0;
 }else{
  /* The mapped corridor bounds every continuous-course step. */
  float rem=distance(i->x,i->y,x,y);
  float step=local_forward_step(i,rem);
  if(step<=ROBOT_V43_DISTANCE_TOL_MM||(step<10.0f&&step<rem)){
#if ROBOT_CONTINUOUS_COURSE
   if(s->replans>=max_replans())return fail(i,m,R162_TRACKING);
   s->replans++;
   short_advance=1;
   corrections=0;
   enter(R162_STOPPING,i);
#else
   clear_ms=0;
#endif
   return 1;
  }
  step_target_x=i->x+(x-i->x)*step/rem;step_target_y=i->y+(y-i->y)*step/rem;
  s->local_target_x=step_target_x;s->local_target_y=step_target_y;
  if(!segment_clear(i->x,i->y,step_target_x,step_target_y))return fail(i,m,R162_UNSAFE);
  m->speed_cap_rpm=detour_forward_cap(i);
  if(forward(step/s->scale,i->gyro_rad+error*RAD)){enter(R162_FORWARD_WAIT,i);was_hold=0;}
 }
 return 1;
}
