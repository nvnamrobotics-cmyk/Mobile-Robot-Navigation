#ifndef LASER_BACKEND_H
#define LASER_BACKEND_H
#include "stm32f1xx_hal.h"
#include <stdint.h>
/* Slot 0: LEFT (PB3), 1: FRONT (PA15), 2: RIGHT (PA12), per .ioc labels. */
void LaserBackend_AllShutdown(void);
HAL_StatusTypeDef LaserBackend_Init(uint8_t slot,I2C_HandleTypeDef *i2c,uint8_t addr7);
/* HAL_BUSY = sample not yet ready; keep last valid measurement until stale timeout. */
HAL_StatusTypeDef LaserBackend_Read(uint8_t slot,uint16_t *distance_mm,uint8_t *range_status);
uint8_t LaserBackend_IsReady(uint8_t slot);
#endif
