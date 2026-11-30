#ifndef R164_TERMINAL_H
#define R164_TERMINAL_H
#include "r162_dynamic.h"
/* The only permitted boundary crossings are straight, bounded motion at
 * the known start/finish apertures. All normal IR and ToF guards persist. */
uint8_t R164_LinePermitted(const R162Input *raw,const MotionRuntime *m);
void R164_RecoveryAdvanceClocks(uint32_t elapsed);
uint8_t R164_ExitUpdate(const R162Input *raw,MotionRuntime *m,
 uint8_t (*turn)(float),uint8_t (*forward)(float,float));
#endif
