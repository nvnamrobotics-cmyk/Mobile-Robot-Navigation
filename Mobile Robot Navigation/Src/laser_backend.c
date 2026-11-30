/* Backend thuc su cho 3 VL53L0X qua ST PAL (STSW-IMG005). */
#include "laser_backend.h"
#include "vl53l0x_api.h"
#include "vl53l0x_platform.h"
#include "main.h"
#include <string.h>

static VL53L0X_Dev_t sensor[3];
static uint8_t ready[3];
static uint8_t bad_reads[3];
static GPIO_TypeDef *const xport[3] = {XSHUT_LEFT_GPIO_Port,XSHUT_FRONT_GPIO_Port,XSHUT_RIGHT_GPIO_Port};
static const uint16_t xpin[3] = {XSHUT_LEFT_Pin,XSHUT_FRONT_Pin,XSHUT_RIGHT_Pin};

void LaserBackend_AllShutdown(void)
{
  for(uint8_t i=0;i<3;i++) {
    ready[i]=0;
    bad_reads[i]=0;
    HAL_GPIO_WritePin(xport[i],xpin[i],GPIO_PIN_RESET);
  }
}

HAL_StatusTypeDef LaserBackend_Init(uint8_t slot, I2C_HandleTypeDef *i2c, uint8_t addr7)
{
  if(slot>2 || !i2c || addr7<0x08 || addr7>0x77) return HAL_ERROR;
  HAL_GPIO_WritePin(xport[slot],xpin[slot],GPIO_PIN_SET);
  HAL_Delay(15);
  memset(&sensor[slot],0,sizeof sensor[slot]);
  sensor[slot].I2cDevAddr=0x52; /* 0x29 shifted for HAL */
  if(HAL_I2C_IsDeviceReady(i2c,0x52,2,40)!=HAL_OK) goto fail;
  /* ST PAL argument is 8-bit address: SetDeviceAddress divides by 2. */
  if(VL53L0X_SetDeviceAddress(&sensor[slot],(uint8_t)(addr7<<1))!=VL53L0X_ERROR_NONE) goto fail;
  sensor[slot].I2cDevAddr=(uint8_t)(addr7<<1);
  if(HAL_I2C_IsDeviceReady(i2c,sensor[slot].I2cDevAddr,2,40)!=HAL_OK) goto fail;
  if(VL53L0X_DataInit(&sensor[slot])!=VL53L0X_ERROR_NONE) goto fail;
  if(VL53L0X_StaticInit(&sensor[slot])!=VL53L0X_ERROR_NONE) goto fail;
  uint8_t vhv=0, phase=0;
  uint32_t spad_count=0; uint8_t aperture=0;
  if(VL53L0X_PerformRefSpadManagement(&sensor[slot],&spad_count,&aperture)!=VL53L0X_ERROR_NONE) goto fail;
  if(VL53L0X_PerformRefCalibration(&sensor[slot],&vhv,&phase)!=VL53L0X_ERROR_NONE) goto fail;
  /* Continuous ranging keeps conversion in sensor hardware, not blocking MCU. */
  if(VL53L0X_SetDeviceMode(&sensor[slot],VL53L0X_DEVICEMODE_CONTINUOUS_RANGING)!=VL53L0X_ERROR_NONE) goto fail;
  if(VL53L0X_StartMeasurement(&sensor[slot])!=VL53L0X_ERROR_NONE) goto fail;
  bad_reads[slot]=0;
  ready[slot]=1;
  return HAL_OK;
fail:
  /* Keep devices with failed init offline; no invalid readings marked free. */
  HAL_GPIO_WritePin(xport[slot],xpin[slot],GPIO_PIN_RESET);
  ready[slot]=0;
  return HAL_ERROR;
}

/* Returns HAL_BUSY when ranging is not complete (normal, not an error).
 * The PAL uses short synchronous I2C transactions for polling/reading, but
 * NEVER waits for sensor integration time here. */
HAL_StatusTypeDef LaserBackend_Read(uint8_t slot,uint16_t *distance_mm,uint8_t *range_status)
{
  if(distance_mm) *distance_mm=0;
  if(range_status) *range_status=255;
  if(slot>2 || !ready[slot] || !distance_mm || !range_status) return HAL_ERROR;
  uint8_t data_ready=0;
  if(VL53L0X_GetMeasurementDataReady(&sensor[slot],&data_ready)!=VL53L0X_ERROR_NONE) goto fail;
  if(!data_ready) return HAL_BUSY;
  VL53L0X_RangingMeasurementData_t m;
  if(VL53L0X_GetRangingMeasurementData(&sensor[slot],&m)!=VL53L0X_ERROR_NONE) goto fail;
  if(VL53L0X_ClearInterruptMask(&sensor[slot],0)!=VL53L0X_ERROR_NONE) goto fail;
  bad_reads[slot]=0;
  *distance_mm=m.RangeMilliMeter;
  *range_status=m.RangeStatus;
  return HAL_OK;
fail:
  if(bad_reads[slot]<255U) bad_reads[slot]++;
  if(bad_reads[slot]>=5U) ready[slot]=0;
  return HAL_ERROR;
}

uint8_t LaserBackend_IsReady(uint8_t slot) { return slot<3?ready[slot]:0; }
