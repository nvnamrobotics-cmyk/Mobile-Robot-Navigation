#include "wheel_speed_pi.h"
#include "robot_config.h"
#include <string.h>
#include <math.h>

void WheelSpeedPI_Reset(WheelSpeedPI *s)
{
  memset(s, 0, sizeof(*s));
}

void WheelSpeedPI_Update(WheelSpeedPI *s, float target_rpm, float measured_rpm,
                         float dt_s, float pwm_floor)
{
  if (!isfinite(dt_s) || !isfinite(target_rpm) || !isfinite(measured_rpm) ||
      !isfinite(pwm_floor) || dt_s <= 0.0f || dt_s > 0.150f) {
    WheelSpeedPI_Reset(s); return;
  }
  s->actual_rpm = measured_rpm;
  s->filtered_rpm += ROBOT_V42_ENCODER_LPF_ALPHA * (measured_rpm - s->filtered_rpm);
  s->target_rpm = target_rpm;
  s->error_rpm = target_rpm - s->filtered_rpm;
  if (target_rpm > -0.01f && target_rpm < 0.01f) {
    s->integral=0.0f;
    s->pwm=0;
    s->saturated=0U;
    return;
  }
  /* Symmetric PI magnitude: permits reverse wheel rotation for in-place turns. */
  const float direction=(target_rpm>=0.0f)?1.0f:-1.0f;
  const float magnitude=direction*target_rpm;
  const float measured=direction*measured_rpm;
  float error=magnitude-direction*s->filtered_rpm;
  /* React to overspeed before the low-pass filter catches up. */
  if(measured>magnitude+ROBOT_R152_OVERSPEED_RPM)
    error=fminf(error,magnitude-measured);
  const float ff=ROBOT_V42_FF_PERMILLE*(magnitude/ROBOT_V42_TARGET_RPM);
  const float cap=(float)ROBOT_V42_PWM_LIMIT_PERMILLE;
  /* The former continuous floor caused saturation at 35–39 RPM.
   * Keep breakaway assistance only on the first stopped-wheel start. */
  if(fabsf(measured_rpm)>=ROBOT_R152_MOVING_RPM ||
     s->boost_elapsed_s>=ROBOT_R152_START_BOOST_S)s->boost_done=1U;
  float floor=0.0f;
  if(!s->boost_done && error>0.0f){
    floor=fmaxf(0.0f,fminf(pwm_floor,cap));
    s->boost_elapsed_s+=dt_s;
  }
  float trial_i=s->integral+ROBOT_V42_KI*error*dt_s;
  trial_i=fmaxf(-cap,fminf(trial_i,cap));
  float request=ff+ROBOT_V42_KP*error+trial_i;
  if(!((request>cap && error>0.0f) || (request<floor && error<0.0f))) {
    s->integral=trial_i;
  }
  request=ff+ROBOT_V42_KP*error+s->integral;
  s->saturated=(uint8_t)(request>cap || request<floor);
  if(request>cap) request=cap;
  if(request<floor) request=floor;
  s->pwm=(int16_t)(direction*(float)((int16_t)(request+0.5f)));
}
