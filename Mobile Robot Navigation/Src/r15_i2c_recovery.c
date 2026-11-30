#include "r15_i2c_recovery.h"
#include "i2c.h"

#define SCL GPIO_PIN_6
#define SDA GPIO_PIN_7
uint8_t R15I2c_LineLevels(void)
{
  return (uint8_t)((HAL_GPIO_ReadPin(GPIOB,SCL)==GPIO_PIN_SET?1U:0U) |
                  (HAL_GPIO_ReadPin(GPIOB,SDA)==GPIO_PIN_SET?2U:0U));
}
static void release(uint16_t pins){HAL_GPIO_WritePin(GPIOB,pins,GPIO_PIN_SET);}
static void pull_low(uint16_t pins){HAL_GPIO_WritePin(GPIOB,pins,GPIO_PIN_RESET);}
static uint8_t wait_scl(void)
{
  for(uint8_t n=0;n<5U;n++){
    if(R15I2c_LineLevels()&1U)return 1U;
    HAL_Delay(1U);
  }
  return 0U;
}
R15BusResult R15I2c_Clear(void)
{
  (void)HAL_I2C_DeInit(&hi2c1);
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_FORCE_RESET();__HAL_RCC_I2C1_RELEASE_RESET();
  GPIO_InitTypeDef gpio={0};
  gpio.Pin=SCL|SDA;gpio.Mode=GPIO_MODE_OUTPUT_OD;
  gpio.Pull=GPIO_NOPULL;gpio.Speed=GPIO_SPEED_FREQ_HIGH;
  release(SCL|SDA);HAL_GPIO_Init(GPIOB,&gpio);
  HAL_Delay(1U);
  if(!wait_scl())return R15_BUS_SCL_LOW;
  /* I2C bus clear: up to nine released-high clocks with SDA released. */
  for(uint8_t n=0;n<9U && !(R15I2c_LineLevels()&2U);n++){
    pull_low(SCL);HAL_Delay(1U);
    release(SCL);
    if(!wait_scl())return R15_BUS_SCL_LOW;
    HAL_Delay(1U);
  }
  if(!(R15I2c_LineLevels()&2U))return R15_BUS_SDA_LOW;
  /* Generate STOP, including actual low/high transitions for the F1 filter. */
  pull_low(SDA);HAL_Delay(1U);pull_low(SCL);HAL_Delay(1U);
  release(SCL);
  if(!wait_scl()){release(SDA);return R15_BUS_SCL_LOW;}
  release(SDA);HAL_Delay(1U);
  if(R15I2c_LineLevels()!=3U)return R15_BUS_SDA_LOW;
  /* HAL re-applies AF open drain and clock configuration from hi2c1.Init. */
  if(HAL_I2C_Init(&hi2c1)!=HAL_OK)return R15_BUS_HAL_INIT;
  if(__HAL_I2C_GET_FLAG(&hi2c1,I2C_FLAG_BUSY))return R15_BUS_BUSY;
  return R15_BUS_OK;
}
