#ifndef R15_I2C_RECOVERY_H
#define R15_I2C_RECOVERY_H
#include <stdint.h>
typedef enum {
  R15_BUS_OK=0,R15_BUS_SCL_LOW=1,R15_BUS_SDA_LOW=2,
  R15_BUS_HAL_INIT=3,R15_BUS_BUSY=4
} R15BusResult;
/* Read line levels (bit0=SCL, bit1=SDA). */
uint8_t R15I2c_LineLevels(void);
/* Only called with motors off and stationary. Uses open drain and bounded delay. */
R15BusResult R15I2c_Clear(void);
#endif
