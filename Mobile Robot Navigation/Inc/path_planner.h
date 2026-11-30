#ifndef PATH_PLANNER_H
#define PATH_PLANNER_H
#include <stdint.h>
#define GRID_W 36
#define GRID_H 24
#define GRID_N (GRID_W*GRID_H)
#define GRID_UNKNOWN 2U
#define GRID_FREE 0U
#define GRID_OCCUPIED 1U
/* V5.3-B: conservative 8-connected A*, cost 10 axial / 14 diagonal.
 * map must represent expanded robot footprint, including placement tolerance.
 * Diagonal motion requires BOTH neighboring orthogonal cells free.
 * UNKNOWN is NEVER considered traversable. No motor-side effects. */
void Map_ResetUnknown(void);
void Map_Set(uint8_t x,uint8_t y,uint8_t value);
uint8_t Map_Get(uint8_t x,uint8_t y);
/* Includes start and goal, returns 0 on blocked/no path/short buffer.
 * Output path remains unmodified on short-buffer failure. */
/* One search at a time. The overlay stays fixed until the caller finishes.
 * After exhaustion the tree can supply routes to any reached grid cell. */
typedef enum {PLANNER_SEARCH_MORE,PLANNER_SEARCH_GOAL,PLANNER_SEARCH_EXHAUSTED} PlannerSearchResult;
uint8_t Planner_SearchBegin(uint8_t sx,uint8_t sy,uint8_t gx,uint8_t gy);
/* Bit i requests column first_gx+i on row gy. Each closed goal is reported
 * once, with its column available until the next goal is reported. */
uint8_t Planner_SearchBeginRow(uint8_t sx,uint8_t sy,uint8_t first_gx,uint8_t gy,uint16_t goals);
uint8_t Planner_SearchGoalX(void);
PlannerSearchResult Planner_SearchStep(uint8_t budget);
uint16_t Planner_SearchPathTo(uint8_t gx,uint8_t gy,uint16_t *out,uint16_t cap);
uint16_t Planner_AStar(uint8_t sx,uint8_t sy,uint8_t gx,uint8_t gy,
                       uint16_t *path,uint16_t max_path);
/* Conservative grid supercover line-of-sight between CELL CENTERS.
 * Exact grid-vertex crossings require both side cells to be free.
 * A clear segment permits waypoint reduction, not direct motor permission. */
uint8_t Planner_SegmentClear(uint8_t ax,uint8_t ay,uint8_t bx,uint8_t by);
/* Optional geometric segment guard for a LOADED physical arena. NULL restores
 * generic grid-only tests. Guard must not access the A* scratch arrays. */
typedef uint8_t (*PlannerSegmentGuard)(uint8_t ax,uint8_t ay,uint8_t bx,uint8_t by);
void Planner_SetSegmentGuard(PlannerSegmentGuard guard);
/* Temporary, synchronous overlay used only while evaluating a detour.
 * A callback may REMOVE free cells, never clear an occupied/unknown cell. */
typedef uint8_t (*PlannerCellGuard)(uint8_t x,uint8_t y);
void Planner_SetOverlay(PlannerCellGuard cell,PlannerSegmentGuard segment);
#endif
