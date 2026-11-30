#ifndef COMPETITION_ARENA_H
#define COMPETITION_ARENA_H
#include <stdint.h>
#include "path_planner.h"
/* Stage V5.3-B: 1800 x 1200 mm; 36 x 24 planning cells of 50 mm.
 * Map origin TOP-LEFT, x increases rightward, y increases downward.
 * Coordinates in ArenaSurvey are indices of cell centers, NOT mm.
 * The real-world image and official rules must be checked before surveyed=1.
 * Motor output is not owned by this module. */
#define ARENA_CELL_MM 50U
/* Fixed-only race trial. This does NOT assert four random slots are known. */
#define ARENA_FIXED_MARGIN_MM 10U
#define ARENA_FIXED_SAMPLING_MM 7U
#define ARENA_STATIC_OBSTACLES 17U
#define ARENA_RANDOM_SLOTS 4U   /* Rules 2026-10-12: ONE block among FOUR slots. */
#define ARENA_MAX_TEMP 4U
/* User-confirmed body is a 100 mm DIAMETER CIRCLE, no protruding components.
 * Occupancy dilates conservatively in square cell neighborhoods; this is NOT
 * an exact Euclidean offset and can reject physically valid narrow passages. */
#define ARENA_ROBOT_RADIUS_MM 50U
#define ARENA_BODY_RADIUS_CELLS 1U
#define ARENA_BLOCK_HALF_WIDTH_CELLS 1U  /* Physical block: 100 x 100 mm. */
#define ARENA_CLEARANCE_CELLS (ARENA_BODY_RADIUS_CELLS+ARENA_BLOCK_HALF_WIDTH_CELLS)
typedef struct { uint8_t x,y; } ArenaCell;
typedef struct { uint8_t x0,y0,x1,y1; } ArenaRect;
typedef enum {
  ARENA_CAND_UNKNOWN=0, ARENA_CAND_FREE=1, ARENA_CAND_BLOCKED=2
} ArenaCandidateState;
typedef struct {
  ArenaCell fixed[ARENA_STATIC_OBSTACLES];
  ArenaRect forbidden_u;
  ArenaCell start;
  ArenaCell goal;
  uint8_t surveyed;  /* 1 ONLY after physically checking all geometry. */
  uint8_t candidate_count;
  ArenaCell candidate[ARENA_RANDOM_SLOTS];
} ArenaSurvey;
typedef enum {
  ARENA_OK=0, ARENA_NOT_SURVEYED=1, ARENA_BAD_GEOMETRY=2,
  ARENA_START_OR_GOAL_BLOCKED=3, ARENA_NO_ROUTE=4, ARENA_SHORT_BUFFER=5,
  ARENA_BAD_OBSERVATION=6
} ArenaResult;
/* Load surveyed static coordinates and candidate slots; unknown slots are
 * conservatively reserved and NOT treated as free until observation confirms.
 * The map remains unavailable until the survey is valid. */
ArenaResult Arena_LoadSurvey(const ArenaSurvey *survey);
/* Physical reference centers in mm; origin bottom-left, no random obstacles.
 * This is a restricted fixed-17 planning profile, NOT official full-map validation. */
typedef struct {uint16_t x_mm,y_mm;} ArenaPointMm;
ArenaResult Arena_LoadFixedOnly(const ArenaSurvey *survey,
                               const ArenaPointMm centers[ARENA_STATIC_OBSTACLES]);
/* The four candidate locations are mutually exclusive in the competition.
 * A sensed FREE is still a hypothesis; caller must provide reliable observation.
 * Changing a candidate or temporary obstacle invalidates old RoutePlan revisions. */
ArenaResult Arena_SetCandidate(uint8_t index,ArenaCandidateState state);
ArenaCandidateState Arena_GetCandidate(uint8_t index);
uint8_t Arena_GetCandidateCount(void);
ArenaResult Arena_AddTemporaryBlock(ArenaCell block);
ArenaResult Arena_ClearTemporaryBlocks(void);
uint32_t Arena_GetRevision(void);
ArenaResult Arena_Route(ArenaCell from,ArenaCell to,uint16_t *nodes,uint16_t cap,uint16_t *length);
uint8_t Arena_IsReady(void);
uint8_t Arena_IsFree(ArenaCell cell);
/* Fixed-only surveyed geometry helpers, millimetres bottom-left origin.
 * For mapping, near-known includes walls and forbidden zone. */
/* First physical surveyed box hit by a unit ray; 0 means no box in range.
 * The forbidden U area and arena border are not assumed solid walls. */
float Arena_KnownRayRange(float ox,float oy,float ux,float uy,float max_mm);
/* Exact distance test: a swept circular footprint against axis-aligned rectangle. */
uint8_t Arena_SegmentAvoidsRect(float x,float y,float a,float b,float x0,float y0,float x1,float y1,float radius);
typedef enum {ARENA_GATE_NONE,ARENA_GATE_START,ARENA_GATE_FINISH} ArenaGate;
uint8_t Arena_GatedSegmentClear(float x0,float y0,float x1,float y1,ArenaGate gate);
uint8_t Arena_WorldSegmentClear(float x0,float y0,float x1,float y1);
/* Detour execution and planning use separate clearances at T15 and T17. */
uint8_t Arena_DetourSegmentClear(float x0,float y0,float x1,float y1);
uint8_t Arena_DetourPlanSegmentClear(float x0,float y0,float x1,float y1);
/* Straight exit corridor for an A* detour, with the local T16 clearance. */
uint8_t Arena_DetourExitClear(float x,float y);
uint8_t Arena_PointNearKnown(float x,float y,float margin_mm);
#endif
