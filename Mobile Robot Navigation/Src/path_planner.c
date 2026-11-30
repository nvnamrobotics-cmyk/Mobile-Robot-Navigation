#include "path_planner.h"
#include <string.h>
/* All scratch memory is static: no heap and no 1.7KB frame on STM32 stack. */
static uint8_t map[GRID_N];
static PlannerSegmentGuard segment_guard;
static PlannerCellGuard overlay_cell;
static PlannerSegmentGuard overlay_segment;
void Planner_SetSegmentGuard(PlannerSegmentGuard guard){segment_guard=guard;}
void Planner_SetOverlay(PlannerCellGuard cell,PlannerSegmentGuard segment){
  overlay_cell=cell;overlay_segment=segment;
}
static uint8_t map_initialized; /* Boot must never imply all-free occupancy. */
static uint16_t g_score[GRID_N];
static uint16_t parent[GRID_N];
static uint8_t state[GRID_N];
static uint16_t search_start,search_goal;
static uint16_t row_goal_mask,nearest_goal[GRID_W];
static uint8_t row_goal_first,row_goal_y,reached_goal_x;
static const int8_t dx8[8]={1,1,0,-1,-1,-1,0,1};
static const int8_t dy8[8]={0,1,1,1,0,-1,-1,-1};
void Map_ResetUnknown(void){memset(map,GRID_UNKNOWN,sizeof(map));map_initialized=1U;}
void Map_Set(uint8_t x,uint8_t y,uint8_t v){
  if(!map_initialized)Map_ResetUnknown();
  if(x<GRID_W && y<GRID_H && v<=GRID_UNKNOWN) map[(uint16_t)y*GRID_W+x]=v;
}
uint8_t Map_Get(uint8_t x,uint8_t y){
  if(x>=GRID_W||y>=GRID_H)return GRID_OCCUPIED;
  if(!map_initialized)return GRID_UNKNOWN;
  uint8_t value=map[(uint16_t)y*GRID_W+x];
  return value==GRID_FREE && overlay_cell && !overlay_cell(x,y)?GRID_OCCUPIED:value;
}
static uint8_t free_xy(int16_t x,int16_t y){
  return map_initialized&&x>=0&&y>=0&&x<GRID_W&&y<GRID_H &&
         Map_Get((uint8_t)x,(uint8_t)y)==GRID_FREE;
}
static uint16_t octile(uint16_t a,uint16_t b){
  uint16_t ax=a%GRID_W,ay=a/GRID_W,bx=b%GRID_W,by=b/GRID_W;
  uint16_t x=(ax>bx)?ax-bx:bx-ax;
  uint16_t y=(ay>by)?ay-by:by-ay;
  uint16_t diag=(x<y)?x:y;
  return (uint16_t)(10U*(x+y)-6U*diag); /* (14*diag)+(10*remaining) */
}
static void reset_search(uint8_t sx,uint8_t sy){
  search_start=(uint16_t)sy*GRID_W+sx;
  memset(state,0,sizeof(state));
  for(uint16_t k=0;k<GRID_N;k++){g_score[k]=UINT16_MAX;parent[k]=UINT16_MAX;}
  g_score[search_start]=0;state[search_start]=1U;
}
uint8_t Planner_SearchBegin(uint8_t sx,uint8_t sy,uint8_t gx,uint8_t gy){
  if(!free_xy(sx,sy)||!free_xy(gx,gy))return 0U;
  row_goal_mask=0U;
  search_goal=(uint16_t)gy*GRID_W+gx;
  reset_search(sx,sy);
  return 1U;
}
uint8_t Planner_SearchBeginRow(uint8_t sx,uint8_t sy,uint8_t first_gx,uint8_t gy,uint16_t goals){
  if(!free_xy(sx,sy))return 0U;
  uint16_t valid=0U;
  for(uint8_t i=0;i<16U;i++)
    if((goals&(1U<<i))&&free_xy((int16_t)first_gx+i,gy))valid|=(uint16_t)(1U<<i);
  if(!valid)return 0U;

  row_goal_mask=valid;
  row_goal_first=first_gx;
  row_goal_y=gy;
  /* All goals share a row, so the nearest column minimizes octile distance.
   * Keep this heuristic fixed while reporting goals from the same search. */
  for(uint8_t x=0;x<GRID_W;x++){
    int best_dx=GRID_W;
    for(uint8_t i=0;i<16U;i++){
      if(!(valid&(1U<<i)))continue;
      int dx=first_gx+i-x;
      if(dx<0)dx=-dx;
      if(dx>=best_dx)continue;
      best_dx=dx;
      nearest_goal[x]=(uint16_t)gy*GRID_W+first_gx+i;
    }
  }
  reset_search(sx,sy);
  return 1U;
}
uint8_t Planner_SearchGoalX(void){return reached_goal_x;}

PlannerSearchResult Planner_SearchStep(uint8_t budget){
  while(budget--){
    uint16_t current=UINT16_MAX,lowest=UINT16_MAX;
    for(uint16_t k=0;k<GRID_N;k++)if(state[k]==1U){
      uint16_t target=row_goal_mask?nearest_goal[k%GRID_W]:search_goal;
      uint16_t f=(uint16_t)(g_score[k]+octile(k,target));
      if(current==UINT16_MAX||f<lowest){current=k;lowest=f;}
    }
    if(current==UINT16_MAX)return PLANNER_SEARCH_EXHAUSTED;
    state[current]=2U;
    const int16_t x=(int16_t)(current%GRID_W),y=(int16_t)(current/GRID_W);
    for(uint8_t dir=0;dir<8U;dir++){
      const int16_t nx=x+dx8[dir],ny=y+dy8[dir];
      if(!free_xy(nx,ny))continue;
      if(dx8[dir]!=0&&dy8[dir]!=0){
        /* Prevent cutting across a blocked or unknown corner. */
        if(!free_xy(nx,y)||!free_xy(x,ny))continue;
      }
      const uint16_t next=(uint16_t)ny*GRID_W+(uint16_t)nx;
      if(state[next]==2U)continue;
      if(segment_guard && !segment_guard((uint8_t)x,(uint8_t)y,(uint8_t)nx,(uint8_t)ny))continue;
      if(overlay_segment && !overlay_segment((uint8_t)x,(uint8_t)y,(uint8_t)nx,(uint8_t)ny))continue;
      const uint16_t new_g=(uint16_t)(g_score[current]+((dx8[dir]!=0&&dy8[dir]!=0)?14U:10U));
      if(new_g<g_score[next]){
        parent[next]=current;g_score[next]=new_g;state[next]=1U;
      }
    }
    /* Expand goal cells so the caller can continue from the same frontier. */
    const int16_t goal_bit=x-row_goal_first;
    if(row_goal_mask?(y==row_goal_y&&goal_bit>=0&&goal_bit<16&&
                      (row_goal_mask&(1U<<goal_bit))):(current==search_goal)){
      reached_goal_x=(uint8_t)x;
      return PLANNER_SEARCH_GOAL;
    }
  }
  return PLANNER_SEARCH_MORE;
}
uint16_t Planner_SearchPathTo(uint8_t gx,uint8_t gy,uint16_t *out,uint16_t cap){
  if(!out||gx>=GRID_W||gy>=GRID_H)return 0U;
  uint16_t goal=(uint16_t)gy*GRID_W+gx;
  if(state[goal]!=2U)return 0U;
  uint16_t count=0U,node=goal;
  while(1){
    if(count>=GRID_N||count>=cap)return 0U;
    count++;
    if(node==search_start)break;
    node=parent[node];if(node==UINT16_MAX)return 0U;
  }
  node=goal;
  for(uint16_t i=count;i>0;i--){
    out[i-1U]=node;
    node=parent[node];
  }
  return count;
}
uint16_t Planner_AStar(uint8_t sx,uint8_t sy,uint8_t gx,uint8_t gy,
                       uint16_t *out,uint16_t cap){
  if(!out||!cap||!Planner_SearchBegin(sx,sy,gx,gy))return 0U;
  PlannerSearchResult result;
  do {result=Planner_SearchStep(64U);}while(result==PLANNER_SEARCH_MORE);
  return result==PLANNER_SEARCH_GOAL?Planner_SearchPathTo(gx,gy,out,cap):0U;
}
/* Grid-supercover traversal from center to center. For a ray crossing an exact
 * cell corner, both side cells AND the destination diagonal cell must be free.
 * This is deliberately stricter than checking only Bresenham center cells. */
uint8_t Planner_SegmentClear(uint8_t ax,uint8_t ay,uint8_t bx,uint8_t by){
  if(!free_xy(ax,ay)||!free_xy(bx,by))return 0U;
  int16_t x=ax,y=ay;
  const int16_t ddx=(int16_t)bx-(int16_t)ax,ddy=(int16_t)by-(int16_t)ay;
  const int16_t nx=(ddx<0)?-ddx:ddx,ny=(ddy<0)?-ddy:ddy;
  const int16_t sx=(ddx>0)?1:-1,sy=(ddy>0)?1:-1;
  int16_t ix=0,iy=0;
  while(ix<nx||iy<ny){
    /* Integer comparison of distances to next vertical/horizontal grid edges. */
    const int32_t a=(int32_t)(2*ix+1)*ny;
    const int32_t b=(int32_t)(2*iy+1)*nx;
    if(a==b){
      if(!free_xy(x+sx,y)||!free_xy(x,y+sy))return 0U;
      x+=sx;y+=sy;ix++;iy++;
    }else if(a<b){x+=sx;ix++;}
    else{y+=sy;iy++;}
    if(!free_xy(x,y))return 0U;
  }
  if(segment_guard && !segment_guard(ax,ay,bx,by))return 0U;
  if(overlay_segment && !overlay_segment(ax,ay,bx,by))return 0U;
  return 1U;
}
