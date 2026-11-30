#ifndef V53A_MAP_PROFILE_H
#define V53A_MAP_PROFILE_H
#include <stdint.h>
#include "competition_arena.h"
/* The October 2026 rule sheet: 17 fixed 100x100mm blocks, 1 random block
 * in ONE of FOUR slots. Source diagram labels T1..T17 and O1..O5; those O
 * marks are NOT assumed to be the four random slots without verification.
 * Geometry is an image-derived DRAFT; never ARM robot from this profile. */
#define V53A_ARENA_WIDTH_MM 1800U
#define V53A_ARENA_HEIGHT_MM 1200U
#define V53A_FIXED_COUNT ARENA_STATIC_OBSTACLES
#define V53A_OFFICIAL_RANDOM_SLOT_COUNT 4U
#define V53A_REQUIRED_OBSTACLE_MM 100U
typedef struct {uint16_t x_mm,y_from_bottom_mm;} V53A_PointMm;
/* Exact table of IMAGE-ESTIMATED centers, useful for surveying. */
const V53A_PointMm *V53A_ReferenceFixedMm(void);
/* X measured rightwards from left edge; Y measured upwards from BOTTOM. */
uint8_t V53A_CellFromBottomMm(V53A_PointMm p,ArenaCell *out);
/* Produces only a draft: surveyed=0, unknown start/goal (255), zero random
 * slots. Must never be passed as a real verified competition map. */
void V53A_GetReferenceDraft(ArenaSurvey *out);
/* Gate for competition map: requires measured/surveyed=1 AND four unique
 * random slots plus valid start/goal, then calls Arena_LoadSurvey().
 * No motion or automatic sensor-to-map update is performed. */
ArenaResult V53A_LoadVerified(const ArenaSurvey *measured);
#endif
