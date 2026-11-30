#ifndef VL53L0X_STM32_HAL_PORT_H
#define VL53L0X_STM32_HAL_PORT_H

#include "stm32f1xx_hal.h"

/* Bind a CubeMX-created I2C peripheral before any ST API call. */
void VL53L0X_STM32_BindI2C(I2C_HandleTypeDef *hi2c);

#endif
