#include "v53a_map_profile.h"
#include <string.h>
/* Source: user-supplied "tọa độ.jpg" annotated T1..T17; centers are
 * image-referenced center coordinates, cross-checked by user; NOT onsite measurements.
 * Origin: arena left/bottom, X to right, Y up; units millimeters.
 * User-reviewed image updates: T7 y=900 mm, T14 y=850 mm.
 * U restricted boundary: X=600..1200, Y=0..600 mm (black tape edge).
 * User accepted nominal 17 centers and U boundaries; the circle is 100mm
 * diameter. Do not mark the survey ready until the four random locations,
 * start/goal and position/placement tolerances are entered.  */
static const V53A_PointMm fixed_mm[V53A_FIXED_COUNT]={
  {  50U, 150U}, /* T1  */
  { 550U, 250U}, /* T2  */
  { 300U, 350U}, /* T3  */
  { 550U, 450U}, /* T4  */
  {  50U, 550U}, /* T5  */
  {  50U, 750U}, /* T6  */
  { 350U, 900U}, /* T7  */
  { 450U,1150U}, /* T8  */
  { 650U, 750U}, /* T9  */
  { 750U, 650U}, /* T10 */
  { 850U,1000U}, /* T11 */
  { 950U, 650U}, /* T12 */
  {1150U,1150U}, /* T13 */
  {1250U, 850U}, /* T14 */
  {1450U, 450U}, /* T15 */
  {1450U, 150U}, /* T16 */
  {1750U, 250U}  /* T17 */
};
const V53A_PointMm *V53A_ReferenceFixedMm(void){return fixed_mm;}
uint8_t V53A_CellFromBottomMm(V53A_PointMm p,ArenaCell *out){
  if(!out||p.x_mm>=V53A_ARENA_WIDTH_MM||p.y_from_bottom_mm>=V53A_ARENA_HEIGHT_MM)
    return 0U;
  out->x=(uint8_t)(p.x_mm/ARENA_CELL_MM);
  out->y=(uint8_t)((V53A_ARENA_HEIGHT_MM-1U-p.y_from_bottom_mm)/ARENA_CELL_MM);
  return 1U;
}
void V53A_GetReferenceDraft(ArenaSurvey *out){
  if(!out)return;
  memset(out,0,sizeof(*out));
  for(uint8_t i=0;i<V53A_FIXED_COUNT;i++)
    (void)V53A_CellFromBottomMm(fixed_mm[i],&out->fixed[i]);
  /* Forbidden U from drawing, approx X=600..1200mm, Y(bottom)=0..600mm.
   * Map columns 12..23, rows 12..23; Arena_LoadSurvey dilates by robot radius. */
  out->forbidden_u=(ArenaRect){12U,12U,23U,23U};
  out->start=(ArenaCell){255U,255U}; /* Start is a ZONE, not a point in rules. */
  out->goal=(ArenaCell){255U,255U};  /* Finish is a LINE, not a point in rules. */
  out->surveyed=0U;
  out->candidate_count=0U; /* Four locations not unambiguously marked. */
}
ArenaResult V53A_LoadVerified(const ArenaSurvey *measured){
  if(!measured||measured->surveyed!=1U){
    (void)Arena_LoadSurvey((const ArenaSurvey *)0); /* clear any old map */
    return ARENA_NOT_SURVEYED;
  }
  if(measured->candidate_count!=V53A_OFFICIAL_RANDOM_SLOT_COUNT){
    (void)Arena_LoadSurvey((const ArenaSurvey *)0); /* fail closed on incomplete official profile */
    return ARENA_BAD_GEOMETRY;
  }
  return Arena_LoadSurvey(measured);
}
