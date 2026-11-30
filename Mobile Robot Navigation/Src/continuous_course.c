#include "continuous_course.h"
#include "v53c1_route_executor.h"
#include "v53c_fixed_course.h"
#include "navigation_safety.h"
#include "robot_math.h"
#include <string.h>

#define RAD_PER_DEG 0.01745329252f
#define COURSE_LENGTH_MM 2597.85f
#define COURSE_ALIGN 16U
#define COURSE_TURNING 17U
#define COURSE_TRACKING 18U
#define COURSE_SETTLING 19U

typedef struct {
 int16_t x,y;
 uint8_t marker;
} CoursePoint;
#include "continuous_course_points.h"
#define LAST_POINT ((uint8_t)(sizeof(path)/sizeof(path[0])-1U))

static uint8_t cursor;
static uint32_t tracking_ms;
static float fraction,previous_mm;
static int32_t previous_left,previous_right;

static ArenaGate gate_for(uint8_t segment)
{
 if(segment==0U)return ARENA_GATE_START;
 if(segment>=ROBOT_COURSE_SEGMENTS-1U)return ARENA_GATE_FINISH;
 return ARENA_GATE_NONE;
}

void Continuous_Preview(void)
{
 V53C1Snapshot *s=&v53c1_snapshot;
 memset(s,0,sizeof(*s));
 s->build_attempted=1U;
 s->profile_id=0x17000004UL;
 s->initial_heading_deg=ROBOT_V53D1_START_HEADING_DEG;
 s->map_revision=Arena_GetRevision();
 s->reason=V53C1_BAD_ROUTE;
 uint8_t segment=0;
 for(uint8_t k=0;k<LAST_POINT;k++){
  if(!Arena_GatedSegmentClear(path[k].x,path[k].y,path[k+1U].x,path[k+1U].y,gate_for(segment)))return;
  if(path[k+1U].marker)segment=path[k+1U].marker;
 }
 float heading=s->initial_heading_deg;
 for(uint8_t k=0;k<ROBOT_COURSE_SEGMENTS;k++){
  s->target_heading_deg[k]=headings[k];
  s->target_turn_deg[k]=RobotMath_Wrap180(headings[k]-heading);
  s->target_distance_mm[k]=lengths[k];
  s->segment_status[k]=V53C1_SEG_PREVIEW;
  heading=headings[k];
 }
 s->segment_count=ROBOT_COURSE_SEGMENTS;
 s->command_count=2U;
 s->turn_count=1U;
 s->route_valid=1U;
 s->reason=V53C1_OK;
 s->state=V53C1_READY;
 v53c_fixed_snapshot.route_status=V53_ROUTE_READY;
 v53c_fixed_snapshot.validate_status=V53_ROUTE_READY;
 v53c_fixed_snapshot.waypoints=ROBOT_COURSE_SEGMENTS+1U;
 v53c_fixed_snapshot.legs=ROBOT_COURSE_SEGMENTS;
 v53c_fixed_snapshot.turns=1U;
 v53c_fixed_snapshot.distance_mm_x10=(uint32_t)(COURSE_LENGTH_MM*10.0f);
 v53c_fixed_snapshot.revision=s->map_revision;
}

uint8_t Continuous_Start(uint32_t now)
{
 V53C1Snapshot *s=&v53c1_snapshot;
 if(s->state!=V53C1_READY||!s->route_valid||s->map_revision!=Arena_GetRevision())return 0;
 cursor=0;
 tracking_ms=now-ROBOT_ODOMETRY_PERIOD_MS;
 fraction=previous_mm=0;
 s->state=V53C1_RUNNING;
 s->phase=COURSE_ALIGN;
 s->run_start_ms=now;
 s->segment_started_ms[0]=now;
 s->segment_status[0]=V53C1_SEG_EXECUTING;
 return 1;
}

ArenaCell Continuous_LogCell(uint8_t waypoint)
{
 if(waypoint>ROBOT_COURSE_SEGMENTS)waypoint=ROBOT_COURSE_SEGMENTS;
 const int16_t y=vertices[waypoint][1];
 int16_t row=y>=0?y/50:(y-49)/50;
 /* Unsigned diagnostic protocol reserves apron markers at grid rows 24+. */
 return (ArenaCell){(uint8_t)(vertices[waypoint][0]/50),(uint8_t)(23-row)};
}

uint8_t Continuous_Ahead(const R162Input *i,float range,float *x,float *y)
{
 if(!isfinite(i->x)||!isfinite(i->y)||cursor>=LAST_POINT)return 0;
 for(uint8_t k=cursor;k<LAST_POINT;k++){
  const CoursePoint a=path[k],b=path[k+1U];
  float dx=b.x-a.x,dy=b.y-a.y;
  float t=(k==cursor)?fraction:0.0f;
  float len=RobotMath_NormMm(dx,dy);
  float remain=(1.0f-t)*len;
  if(range<=remain||k+1U==LAST_POINT){
   t=fminf(1.0f,t+range/len);
   *x=a.x+t*dx;
   *y=a.y+t*dy;
   return 1;
  }
  range-=remain;
 }
 return 0;
}

uint8_t Continuous_CorridorClear(const R162Input *i,float x,float y)
{
 return Arena_GatedSegmentClear(i->x,i->y,x,y,gate_for(v53c1_snapshot.current_segment));
}

uint8_t Continuous_LinePermitted(const R162Input *i,const MotionRuntime *m)
{
 const V53C1Snapshot *s=&v53c1_snapshot;
 if(s->state!=V53C1_RUNNING||s->phase!=COURSE_TRACKING||!m->path_active||
    !m->armed||i->sw2||!i->gyro_ok||i->y>ROBOT_R164_LINE_WINDOW_MM)return 0;
 ArenaGate gate=gate_for(s->current_segment);
 if(gate==ARENA_GATE_NONE)return 0;
 if(gate==ARENA_GATE_START){
  if(i->y< -ROBOT_R164_LINE_WINDOW_MM)return 0;
 }else if(i->y<ROBOT_R164_EXIT_IR_MIN_Y_MM)return 0;
 /* The exit tape is a geometric permission. MotionRuntime still checks ToF. */
 const CoursePoint a=path[LAST_POINT-1U],b=path[LAST_POINT];
 float h=gate==ARENA_GATE_START?headings[0]:headings[ROBOT_COURSE_SEGMENTS-1U];
 float expected_x=gate==ARENA_GATE_START?300.0f+(i->y+50.0f)*125.0f/325.0f:
                                                a.x+(i->y-a.y)*(b.x-a.x)/(b.y-a.y);
 return fabsf(i->x-expected_x)<=ROBOT_R164_GATE_X_TOL_MM&&
        fabsf(RobotMath_Wrap180(i->gyro_world_deg-h))<=12.0f&&
        Continuous_CorridorClear(i,i->x,i->y);
}

static void record_marker(const R162Input *i,const MotionRuntime *m,uint8_t marker)
{
 V53C1Snapshot *s=&v53c1_snapshot;
 if(marker!=s->completed_segments+1U)return;
 uint8_t k=marker-1U;
 s->actual_distance_mm[k]=m->travel_mm-previous_mm;
 s->encoder_left[k]=i->left-previous_left;
 s->encoder_right[k]=i->right-previous_right;
 s->peak_pwm_left[k]=m->peak_left;
 s->peak_pwm_right[k]=m->peak_right;
 s->segment_duration_ms[k]=i->now-s->segment_started_ms[k];
 s->segment_status[k]=V53C1_SEG_PASS;
 s->last_completed_waypoint=s->completed_segments=marker;
 previous_mm=m->travel_mm;
 previous_left=i->left;
 previous_right=i->right;
 if(marker<ROBOT_COURSE_SEGMENTS){
  s->current_segment=marker;
  s->segment_started_ms[marker]=i->now;
  s->segment_status[marker]=V53C1_SEG_EXECUTING;
 }
}

static void abort_tracking(const R162Input *i,MotionRuntime *m,uint8_t reason)
{
 MotionRuntime_SensorFault(m,MOTION_REPLAN_FAILED,i->now,i->gyro_rad,i->left,i->right);
 V53C1_RecoveryAbort(i->now,m,reason);
}

static uint8_t finish_pose(const R162Input *i)
{
 return i->y<=ROBOT_R165_FINISH_Y_MM&&i->y>=ROBOT_R164_EXIT_MIN_Y_MM&&
        fabsf(i->x-path[LAST_POINT].x)<=ROBOT_R164_GATE_X_TOL_MM&&
        fabsf(RobotMath_Wrap180(i->gyro_world_deg-headings[ROBOT_COURSE_SEGMENTS-1U]))<12.0f;
}

void Continuous_Update(const R162Input *i,MotionRuntime *m,uint8_t (*turn)(float))
{
 V53C1Snapshot *s=&v53c1_snapshot;
 if(s->state!=V53C1_RUNNING)return;
 s->run_elapsed_ms=i->now-s->run_start_ms;
 if(m->state==MOTION_ABORT){
  V53C1_RecoveryAbort(i->now,m,i->sw2?V53C1_SW2:V53C1_MOTION_ABORT);
  return;
 }
 if(!i->gyro_ok||m->state==MOTION_RECOVERY)return;
 if(s->phase==COURSE_ALIGN){
  if(i->ir||i->sw2){abort_tracking(i,m,i->sw2?V53C1_SW2:V53C1_ENTRY_POSE);return;}
  if(i->now-s->run_start_ms>3500U){abort_tracking(i,m,V53C1_REQUEST_REJECTED);return;}
  if(i->nav!=NAV_HOLD&&turn(headings[0]-i->gyro_world_deg)){
   s->commanded_turn_deg[0]=headings[0]-i->gyro_world_deg;
   s->dispatch_count++;
   s->phase=COURSE_TURNING;
  }
  return;
 }
 if(s->phase==COURSE_TURNING){
  if(m->state!=MOTION_DONE||m->settled_samples<ROBOT_MOTION_SETTLE_SAMPLES)return;
  if(!Continuous_CorridorClear(i,i->x,i->y)){abort_tracking(i,m,V53C1_ENTRY_POSE);return;}
  if(i->sw2||i->ir||i->nav==NAV_HOLD){
   if(i->now-m->stop_ms>3500U)abort_tracking(i,m,V53C1_FRONT_WAIT_TIMEOUT);
   return;
  }
  s->actual_turn_deg[0]=m->actual_deg;
  if(!MotionRuntime_BeginPath(m,COURSE_LENGTH_MM,i->now,i->gyro_rad,i->left,i->right)){
   abort_tracking(i,m,V53C1_REQUEST_REJECTED);return;
  }
  previous_left=i->left;
  previous_right=i->right;
  s->dispatch_count++;
  s->phase=COURSE_TRACKING;
 }
 if(s->phase==COURSE_SETTLING){
  if(m->settled_samples>=ROBOT_MOTION_SETTLE_SAMPLES){
   if(!finish_pose(i)){abort_tracking(i,m,V53C1_EXIT_POSE);return;}
   record_marker(i,m,ROBOT_COURSE_SEGMENTS);
   s->run_stop_ms=i->now;
   s->stop_count++;
   s->state=V53C1_FINISH_REACHED;
   r162_snapshot.flow=7U;
  }else if(i->now-m->stop_ms>ROBOT_MOTION_SETTLE_TIMEOUT_MS){
   abort_tracking(i,m,V53C1_NOT_SETTLED);
  }
  return;
 }

 if(i->now-tracking_ms<ROBOT_ODOMETRY_PERIOD_MS)return;
 tracking_ms=i->now;
 if(!Continuous_CorridorClear(i,i->x,i->y)){
  abort_tracking(i,m,V1661_POSE_PATH_UNSAFE);return;
 }
 if(s->current_segment==ROBOT_COURSE_SEGMENTS-1U&&finish_pose(i)){
  if(MotionRuntime_FinishAtGoal(m,i->now,i->gyro_rad,i->left,i->right))s->phase=COURSE_SETTLING;
  return;
 }

 while(cursor<LAST_POINT){
  const CoursePoint a=path[cursor],b=path[cursor+1U];
  float dx=b.x-a.x,dy=b.y-a.y,len2=dx*dx+dy*dy;
  float px=i->x-a.x,py=i->y-a.y;
  float t=(px*dx+py*dy)/len2;
  if(t<1.0f||cursor+1U==LAST_POINT){
   fraction=fmaxf(fraction,fmaxf(0.0f,fminf(1.0f,t)));
   break;
  }
  /* A pose jump far from the current leg cannot skip its marker. */
  if(fabsf(px*dy-py*dx)>28.0f*sqrtf(len2)){
   abort_tracking(i,m,V1661_POSE_PATH_UNSAFE);return;
  }
  cursor++;
  fraction=0;
  if(b.marker)record_marker(i,m,b.marker);
 }

 float x,y;
 if(!Continuous_Ahead(i,ROBOT_COURSE_LOOKAHEAD_MM,&x,&y)||
    !Continuous_CorridorClear(i,x,y)){
  abort_tracking(i,m,V1661_POSE_PATH_UNSAFE);return;
 }
 float dx=x-i->x,dy=y-i->y,h=i->gyro_world_deg*RAD_PER_DEG;
 float forward=dx*cosf(h)+dy*sinf(h);
 float left=dy*cosf(h)-dx*sinf(h);
 if(!isfinite(forward)||forward<=2.0f||fabsf(left)>forward){
  abort_tracking(i,m,V1661_POSE_PATH_UNSAFE);return;
 }
 float mix=(ROBOT_WHEEL_BASE_M*1000.0f)*left/(dx*dx+dy*dy);
 mix=fmaxf(-0.65f,fminf(0.65f,mix));
 float rpm=ROBOT_COURSE_CRUISE_RPM;
 if(i->y<100.0f)rpm=ROBOT_COURSE_GATE_RPM;
 m->path_left_rpm=rpm*(1.0f-mix);
 m->path_right_rpm=rpm*(1.0f+mix);
}
