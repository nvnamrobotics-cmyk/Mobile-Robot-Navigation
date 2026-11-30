/* STM32F1 HAL port for STSW-IMG005 VL53L0X API.
 * Compatible with user's platform/inc/vl53l0x_platform.h.
 * The ST API's Dev->I2cDevAddr is an 8-bit, LEFT-SHIFTED address:
 * original address 0x52 (7-bit 0x29), custom 0x60/0x62/0x64.
 * No Windows-dependent functions; synchronous access to I2C1.
 */
#include "vl53l0x_platform.h"
#include "vl53l0x_stm32_hal_port.h"
#include <stddef.h>

static I2C_HandleTypeDef *s_i2c = NULL;
#define VL53_I2C_TIMEOUT_MS 20U /* transaction timeout, NOT ranging budget */

void VL53L0X_STM32_BindI2C(I2C_HandleTypeDef *hi2c) { s_i2c = hi2c; }

static VL53L0X_Error write_bytes(VL53L0X_DEV dev, uint8_t reg,
                                  const uint8_t *buf, uint32_t len)
{
    if (!dev || !s_i2c || !buf || len == 0U || len > 65535U)
        return VL53L0X_ERROR_INVALID_PARAMS;
    return (HAL_I2C_Mem_Write(s_i2c, dev->I2cDevAddr, reg,
             I2C_MEMADD_SIZE_8BIT, (uint8_t*)buf, (uint16_t)len,
             VL53_I2C_TIMEOUT_MS) == HAL_OK) ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}
static VL53L0X_Error read_bytes(VL53L0X_DEV dev, uint8_t reg,
                                 uint8_t *buf, uint32_t len)
{
    if (!dev || !s_i2c || !buf || len == 0U || len > 65535U)
        return VL53L0X_ERROR_INVALID_PARAMS;
    return (HAL_I2C_Mem_Read(s_i2c, dev->I2cDevAddr, reg,
             I2C_MEMADD_SIZE_8BIT, buf, (uint16_t)len,
             VL53_I2C_TIMEOUT_MS) == HAL_OK) ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV dev) { (void)dev; return VL53L0X_ERROR_NONE; }
VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV dev) { (void)dev; return VL53L0X_ERROR_NONE; }
VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV dev, uint8_t reg, uint8_t *buf, uint32_t len)
{ return write_bytes(dev, reg, buf, len); }
VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV dev, uint8_t reg, uint8_t *buf, uint32_t len)
{ return read_bytes(dev, reg, buf, len); }
VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV dev, uint8_t reg, uint8_t v)
{ return write_bytes(dev, reg, &v, 1); }
VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV dev, uint8_t reg, uint16_t v)
{ uint8_t b[2]={(uint8_t)(v>>8),(uint8_t)v}; return write_bytes(dev, reg, b, 2); }
VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV dev, uint8_t reg, uint32_t v)
{ uint8_t b[4]={(uint8_t)(v>>24),(uint8_t)(v>>16),(uint8_t)(v>>8),(uint8_t)v}; return write_bytes(dev, reg, b, 4); }
VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV dev, uint8_t reg, uint8_t *v)
{ return read_bytes(dev, reg, v, 1); }
VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV dev, uint8_t reg, uint16_t *v)
{ uint8_t b[2]; if (!v) return VL53L0X_ERROR_INVALID_PARAMS;
  VL53L0X_Error e=read_bytes(dev,reg,b,2); if (e==VL53L0X_ERROR_NONE) *v=((uint16_t)b[0]<<8)|b[1]; return e; }
/*
 * Doc gia tri 32-bit tu VL53L0X.
 * Du lieu gom 4 byte theo thu tu MSB truoc.
 */
VL53L0X_Error VL53L0X_RdDWord(
    VL53L0X_DEV Dev,
    uint8_t index,
    uint32_t *v)
{
    uint8_t buffer[4];

    /* Kiem tra con tro dau ra */
    if (v == NULL)
    {
        return VL53L0X_ERROR_INVALID_PARAMS;
    }

    /* Doc 4 byte qua I2C */
    VL53L0X_Error error =
        VL53L0X_ReadMulti(
            Dev,
            index,
            buffer,
            4
        );

    if (error == VL53L0X_ERROR_NONE)
    {
        *v = ((uint32_t)buffer[0] << 24) |
             ((uint32_t)buffer[1] << 16) |
             ((uint32_t)buffer[2] << 8)  |
             ((uint32_t)buffer[3]);
    }

    return error;
}
VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV dev, uint8_t reg, uint8_t andMask, uint8_t orMask)
{ uint8_t b=0; VL53L0X_Error e=VL53L0X_RdByte(dev,reg,&b);
  if(e!=VL53L0X_ERROR_NONE) return e;
  return VL53L0X_WrByte(dev,reg,(uint8_t)((b&andMask)|orMask)); }
VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV dev)
{ (void)dev; HAL_Delay(1U); return VL53L0X_ERROR_NONE; }
