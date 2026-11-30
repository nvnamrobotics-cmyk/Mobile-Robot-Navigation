#include "motor_control.h"
#include "robot_config.h"
#include "main.h"
#include "tim.h"
#include <string.h>
/* Physical output adopted from the BM2.3 RIGHT-FIRST motor bench.
 * TIM4 CH4=LEFT/PB9, CH3=RIGHT/PB8; same direction polarities.
 * No direct duty command outside MotionRuntime; this is ONLY actuator. */
volatile MotorBridgeSnapshot motor_bridge_snapshot;
void MotorControl_Stop(void)
{
  motor_bridge_snapshot.stop_count++;
  /* BM2.3: zero PWM before toggling any direction GPIO. */
  __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,0U);
  __HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,0U);
  HAL_GPIO_WritePin(AIN1_GPIO_Port,AIN1_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(AIN2_GPIO_Port,AIN2_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN1_GPIO_Port,BIN1_Pin,GPIO_PIN_RESET);
  HAL_GPIO_WritePin(BIN2_GPIO_Port,BIN2_Pin,GPIO_PIN_RESET);
  motor_bridge_snapshot.applied_left=0;
  motor_bridge_snapshot.applied_right=0;
  motor_bridge_snapshot.ccr3_right=0;
  motor_bridge_snapshot.ccr4_left=0;
  motor_bridge_snapshot.ain1=0;
  motor_bridge_snapshot.ain2=0;
  motor_bridge_snapshot.bin1=0;
  motor_bridge_snapshot.bin2=0;
}
void MotorControl_Init(void)
{
  memset((void *)&motor_bridge_snapshot,0,sizeof(motor_bridge_snapshot));
  motor_bridge_snapshot.init_count++;
  MotorControl_Stop();
  if(HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3)!=HAL_OK)motor_bridge_snapshot.pwm_start_failures++;
  if(HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4)!=HAL_OK)motor_bridge_snapshot.pwm_start_failures++;
  MotorControl_Stop();
  motor_bridge_snapshot.tim4_arr=(uint16_t)__HAL_TIM_GET_AUTORELOAD(&htim4);
  motor_bridge_snapshot.tim4_enabled=(uint8_t)((TIM4->CR1 & TIM_CR1_CEN)!=0U);
  motor_bridge_snapshot.ch3_enabled=(uint8_t)((TIM4->CCER & TIM_CCER_CC3E)!=0U);
  motor_bridge_snapshot.ch4_enabled=(uint8_t)((TIM4->CCER & TIM_CCER_CC4E)!=0U);
}
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
static void set_wheel(uint32_t channel,int32_t previous,int32_t duty,
                      GPIO_TypeDef *in1_port,uint16_t in1_pin,
                      GPIO_TypeDef *in2_port,uint16_t in2_pin)
{
  if(previous==duty)return;
  if(duty==0){
    __HAL_TIM_SET_COMPARE(&htim4,channel,0U);
    HAL_GPIO_WritePin(in1_port,in1_pin,GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port,in2_pin,GPIO_PIN_RESET);
    return;
  }
  if(previous==0){
    /* Both inputs are already low from Stop or a zero command. */
    if(duty>0)HAL_GPIO_WritePin(in1_port,in1_pin,GPIO_PIN_SET);
    else HAL_GPIO_WritePin(in2_port,in2_pin,GPIO_PIN_SET);
  }
  uint32_t period=__HAL_TIM_GET_AUTORELOAD(&htim4)+1U;
  uint32_t magnitude=(uint32_t)(duty<0?-duty:duty);
  __HAL_TIM_SET_COMPARE(&htim4,channel,magnitude*period/1000U);
}
#endif
uint8_t MotorControl_SetDuty(int16_t left_permille,int16_t right_permille)
{
  motor_bridge_snapshot.attempts++;
  motor_bridge_snapshot.requested_left=left_permille;
  motor_bridge_snapshot.requested_right=right_permille;
#if ROBOT_MOTION_OUTPUT_ENABLE == 1U
  const int32_t last_l=motor_bridge_snapshot.applied_left;
  const int32_t last_r=motor_bridge_snapshot.applied_right;
  /* Reversal requires a zero output between motion commands. */
  if(left_permille>(int16_t)ROBOT_MOTION_PWM_LIMIT_PERMILLE ||
     left_permille<-(int16_t)ROBOT_MOTION_PWM_LIMIT_PERMILLE ||
     right_permille>(int16_t)ROBOT_MOTION_PWM_LIMIT_PERMILLE ||
     right_permille<-(int16_t)ROBOT_MOTION_PWM_LIMIT_PERMILLE ||
     last_l*left_permille<0 || last_r*right_permille<0){
    motor_bridge_snapshot.rejected++;
    MotorControl_Stop();return 0U;
  }
  int32_t l=(int32_t)left_permille*ROBOT_MOTOR_LEFT_POLARITY;
  int32_t r=(int32_t)right_permille*ROBOT_MOTOR_RIGHT_POLARITY;
  set_wheel(TIM_CHANNEL_4,last_l*ROBOT_MOTOR_LEFT_POLARITY,l,
            AIN1_GPIO_Port,AIN1_Pin,AIN2_GPIO_Port,AIN2_Pin);
  set_wheel(TIM_CHANNEL_3,last_r*ROBOT_MOTOR_RIGHT_POLARITY,r,
            BIN1_GPIO_Port,BIN1_Pin,BIN2_GPIO_Port,BIN2_Pin);
  motor_bridge_snapshot.accepted++;
  motor_bridge_snapshot.applied_left=left_permille;
  motor_bridge_snapshot.applied_right=right_permille;
  if((int32_t)left_permille*left_permille>(int32_t)motor_bridge_snapshot.peak_left*motor_bridge_snapshot.peak_left)
    motor_bridge_snapshot.peak_left=left_permille;
  if((int32_t)right_permille*right_permille>(int32_t)motor_bridge_snapshot.peak_right*motor_bridge_snapshot.peak_right)
    motor_bridge_snapshot.peak_right=right_permille;
  motor_bridge_snapshot.last_write_ms=HAL_GetTick();
  motor_bridge_snapshot.tim4_arr=(uint16_t)__HAL_TIM_GET_AUTORELOAD(&htim4);
  motor_bridge_snapshot.ccr3_right=(uint16_t)TIM4->CCR3;
  motor_bridge_snapshot.ccr4_left=(uint16_t)TIM4->CCR4;
  motor_bridge_snapshot.ain1=(uint8_t)(HAL_GPIO_ReadPin(AIN1_GPIO_Port,AIN1_Pin)==GPIO_PIN_SET);
  motor_bridge_snapshot.ain2=(uint8_t)(HAL_GPIO_ReadPin(AIN2_GPIO_Port,AIN2_Pin)==GPIO_PIN_SET);
  motor_bridge_snapshot.bin1=(uint8_t)(HAL_GPIO_ReadPin(BIN1_GPIO_Port,BIN1_Pin)==GPIO_PIN_SET);
  motor_bridge_snapshot.bin2=(uint8_t)(HAL_GPIO_ReadPin(BIN2_GPIO_Port,BIN2_Pin)==GPIO_PIN_SET);
  motor_bridge_snapshot.tim4_enabled=(uint8_t)((TIM4->CR1 & TIM_CR1_CEN)!=0U);
  motor_bridge_snapshot.ch3_enabled=(uint8_t)((TIM4->CCER & TIM_CCER_CC3E)!=0U);
  motor_bridge_snapshot.ch4_enabled=(uint8_t)((TIM4->CCER & TIM_CCER_CC4E)!=0U);
  return 1U;
#else
  (void)left_permille;(void)right_permille;
  motor_bridge_snapshot.rejected++;
  MotorControl_Stop();return 0U;
#endif
}
