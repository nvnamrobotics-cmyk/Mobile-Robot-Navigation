################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.c 

OBJS += \
./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.o 

C_DEPS += \
./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.d 


# Each subdirectory must supply rules for building sources it contributes
Drivers/VL53L0X/platform/src/%.o Drivers/VL53L0X/platform/src/%.su Drivers/VL53L0X/platform/src/%.cyclo: ../Drivers/VL53L0X/platform/src/%.c Drivers/VL53L0X/platform/src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB -c -I../Drivers/VL53L0X/core/inc -I../Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc -I../Drivers/VL53L0X/platform/inc -I../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F1xx/Include -I../Drivers/CMSIS/Include -Os -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -flto -Oz -fno-unwind-tables -fno-asynchronous-unwind-tables -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Drivers-2f-VL53L0X-2f-platform-2f-src

clean-Drivers-2f-VL53L0X-2f-platform-2f-src:
	-$(RM) ./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.cyclo ./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.d ./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.o ./Drivers/VL53L0X/platform/src/vl53l0x_platform_stm32.su

.PHONY: clean-Drivers-2f-VL53L0X-2f-platform-2f-src

