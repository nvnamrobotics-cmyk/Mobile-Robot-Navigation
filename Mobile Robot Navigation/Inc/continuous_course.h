#ifndef CONTINUOUS_COURSE_H
#define CONTINUOUS_COURSE_H
#include "r162_dynamic.h"

void Continuous_Preview(void);
uint8_t Continuous_Start(uint32_t now);
void Continuous_Update(const R162Input *i, MotionRuntime *m, uint8_t (*turn)(float));
uint8_t Continuous_LinePermitted(const R162Input *i, const MotionRuntime *m);
uint8_t Continuous_Ahead(const R162Input *i, float range, float *x, float *y);
uint8_t Continuous_CorridorClear(const R162Input *i, float x, float y);
ArenaCell Continuous_LogCell(uint8_t waypoint);
#endif
