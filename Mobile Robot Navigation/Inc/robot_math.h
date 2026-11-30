#ifndef ROBOT_MATH_H
#define ROBOT_MATH_H
#include <math.h>
#include <stdint.h>
/* Arena coordinates are in millimetres (< 2 m). Squared components fit
 * binary32 with ample margin. Extreme/nonfinite poses still fail the
 * existing range/finite guards. Reuse sqrtf instead of a second norm
 * implementation from libm. */
static inline float RobotMath_NormMm(float dx,float dy){
    return sqrtf(dx*dx+dy*dy);
}
/* lroundf semantics (nearest, ties away from zero) for inputs already
 * verified to be finite and representable in int16_t. Avoid adding 0.5f
 * before truncation, which could round a near-half value incorrectly. */
static inline int16_t RobotMath_RoundI16(float v){
    int16_t n=(int16_t)v;
    float remainder=v-(float)n;
    if(remainder>=0.5f)return (int16_t)(n+1);
    if(remainder<=-0.5f)return (int16_t)(n-1);
    return n;
}
/* Same signed remainder as fmodf(v,360), followed by normalization.
 * For finite binary32 values use power-of-two multiples of 360, so the
 * subtraction is exact (each subtraction has operands within factor 2).
 * Bounded for all floats, including very large/corrupt finite headings.
 * Typical control angles <360 require no range reduction loop. */
static __attribute__((noinline,unused)) float RobotMath_Wrap180(float v){
    if(!isfinite(v))return 1000.0f;
    float a=fabsf(v);
    if(a>=360.0f){
        const float half=a*0.5f;
        float m=360.0f;
        while(m<=half)m+=m;
        do {
            if(a>=m)a-=m;
            m*=0.5f;
        }while(m>=360.0f);
    }
    a=copysignf(a,v);
    if(a>180.0f)a-=360.0f;
    if(a< -180.0f)a+=360.0f;
    return a;
}
#endif
