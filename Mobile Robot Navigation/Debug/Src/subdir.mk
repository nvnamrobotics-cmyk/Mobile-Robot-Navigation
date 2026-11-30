################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Src/competition_arena.c \
../Src/continuous_course.c \
../Src/d1_start_latch.c \
../Src/gpio.c \
../Src/i2c.c \
../Src/laser_backend.c \
../Src/main.c \
../Src/motion_controller.c \
../Src/motion_runtime.c \
../Src/motor_control.c \
../Src/navigation_safety.c \
../Src/odometry.c \
../Src/path_planner.c \
../Src/r14_telemetry.c \
../Src/r14_uart_dma.c \
../Src/r15_gyro_guard.c \
../Src/r15_i2c_recovery.c \
../Src/r162_dynamic.c \
../Src/r164_terminal.c \
../Src/robot_app.c \
../Src/route_planner.c \
../Src/sensor_fusion.c \
../Src/sensor_quality.c \
../Src/stm32f1xx_hal_msp.c \
../Src/stm32f1xx_it.c \
../Src/syscalls.c \
../Src/sysmem.c \
../Src/system_stm32f1xx.c \
../Src/tim.c \
../Src/usart.c \
../Src/v53a_map_profile.c \
../Src/v53c1_route_executor.c \
../Src/v53c_fixed_course.c \
../Src/v53d1_gate.c \
../Src/wheel_speed_pi.c 

OBJS += \
./Src/competition_arena.o \
./Src/continuous_course.o \
./Src/d1_start_latch.o \
./Src/gpio.o \
./Src/i2c.o \
./Src/laser_backend.o \
./Src/main.o \
./Src/motion_controller.o \
./Src/motion_runtime.o \
./Src/motor_control.o \
./Src/navigation_safety.o \
./Src/odometry.o \
./Src/path_planner.o \
./Src/r14_telemetry.o \
./Src/r14_uart_dma.o \
./Src/r15_gyro_guard.o \
./Src/r15_i2c_recovery.o \
./Src/r162_dynamic.o \
./Src/r164_terminal.o \
./Src/robot_app.o \
./Src/route_planner.o \
./Src/sensor_fusion.o \
./Src/sensor_quality.o \
./Src/stm32f1xx_hal_msp.o \
./Src/stm32f1xx_it.o \
./Src/syscalls.o \
./Src/sysmem.o \
./Src/system_stm32f1xx.o \
./Src/tim.o \
./Src/usart.o \
./Src/v53a_map_profile.o \
./Src/v53c1_route_executor.o \
./Src/v53c_fixed_course.o \
./Src/v53d1_gate.o \
./Src/wheel_speed_pi.o 

C_DEPS += \
./Src/competition_arena.d \
./Src/continuous_course.d \
./Src/d1_start_latch.d \
./Src/gpio.d \
./Src/i2c.d \
./Src/laser_backend.d \
./Src/main.d \
./Src/motion_controller.d \
./Src/motion_runtime.d \
./Src/motor_control.d \
./Src/navigation_safety.d \
./Src/odometry.d \
./Src/path_planner.d \
./Src/r14_telemetry.d \
./Src/r14_uart_dma.d \
./Src/r15_gyro_guard.d \
./Src/r15_i2c_recovery.d \
./Src/r162_dynamic.d \
./Src/r164_terminal.d \
./Src/robot_app.d \
./Src/route_planner.d \
./Src/sensor_fusion.d \
./Src/sensor_quality.d \
./Src/stm32f1xx_hal_msp.d \
./Src/stm32f1xx_it.d \
./Src/syscalls.d \
./Src/sysmem.d \
./Src/system_stm32f1xx.d \
./Src/tim.d \
./Src/usart.d \
./Src/v53a_map_profile.d \
./Src/v53c1_route_executor.d \
./Src/v53c_fixed_course.d \
./Src/v53d1_gate.d \
./Src/wheel_speed_pi.d 


# Each subdirectory must supply rules for building sources it contributes
Src/%.o Src/%.su Src/%.cyclo: ../Src/%.c Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB -c -I../Drivers/VL53L0X/core/inc -I../Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc -I../Drivers/VL53L0X/platform/inc -I../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F1xx/Include -I../Drivers/CMSIS/Include -Os -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -flto -Oz -fno-unwind-tables -fno-asynchronous-unwind-tables -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Src

clean-Src:
	-$(RM) ./Src/competition_arena.cyclo ./Src/competition_arena.d ./Src/competition_arena.o ./Src/competition_arena.su ./Src/continuous_course.cyclo ./Src/continuous_course.d ./Src/continuous_course.o ./Src/continuous_course.su ./Src/d1_start_latch.cyclo ./Src/d1_start_latch.d ./Src/d1_start_latch.o ./Src/d1_start_latch.su ./Src/gpio.cyclo ./Src/gpio.d ./Src/gpio.o ./Src/gpio.su ./Src/i2c.cyclo ./Src/i2c.d ./Src/i2c.o ./Src/i2c.su ./Src/laser_backend.cyclo ./Src/laser_backend.d ./Src/laser_backend.o ./Src/laser_backend.su ./Src/main.cyclo ./Src/main.d ./Src/main.o ./Src/main.su ./Src/motion_controller.cyclo ./Src/motion_controller.d ./Src/motion_controller.o ./Src/motion_controller.su ./Src/motion_runtime.cyclo ./Src/motion_runtime.d ./Src/motion_runtime.o ./Src/motion_runtime.su ./Src/motor_control.cyclo ./Src/motor_control.d ./Src/motor_control.o ./Src/motor_control.su ./Src/navigation_safety.cyclo ./Src/navigation_safety.d ./Src/navigation_safety.o ./Src/navigation_safety.su ./Src/odometry.cyclo ./Src/odometry.d ./Src/odometry.o ./Src/odometry.su ./Src/path_planner.cyclo ./Src/path_planner.d ./Src/path_planner.o ./Src/path_planner.su ./Src/r14_telemetry.cyclo ./Src/r14_telemetry.d ./Src/r14_telemetry.o ./Src/r14_telemetry.su ./Src/r14_uart_dma.cyclo ./Src/r14_uart_dma.d ./Src/r14_uart_dma.o ./Src/r14_uart_dma.su ./Src/r15_gyro_guard.cyclo ./Src/r15_gyro_guard.d ./Src/r15_gyro_guard.o ./Src/r15_gyro_guard.su ./Src/r15_i2c_recovery.cyclo ./Src/r15_i2c_recovery.d ./Src/r15_i2c_recovery.o ./Src/r15_i2c_recovery.su ./Src/r162_dynamic.cyclo ./Src/r162_dynamic.d ./Src/r162_dynamic.o ./Src/r162_dynamic.su ./Src/r164_terminal.cyclo ./Src/r164_terminal.d ./Src/r164_terminal.o ./Src/r164_terminal.su ./Src/robot_app.cyclo ./Src/robot_app.d ./Src/robot_app.o ./Src/robot_app.su ./Src/route_planner.cyclo ./Src/route_planner.d ./Src/route_planner.o ./Src/route_planner.su ./Src/sensor_fusion.cyclo ./Src/sensor_fusion.d ./Src/sensor_fusion.o ./Src/sensor_fusion.su ./Src/sensor_quality.cyclo ./Src/sensor_quality.d ./Src/sensor_quality.o ./Src/sensor_quality.su ./Src/stm32f1xx_hal_msp.cyclo ./Src/stm32f1xx_hal_msp.d ./Src/stm32f1xx_hal_msp.o ./Src/stm32f1xx_hal_msp.su ./Src/stm32f1xx_it.cyclo ./Src/stm32f1xx_it.d ./Src/stm32f1xx_it.o ./Src/stm32f1xx_it.su ./Src/syscalls.cyclo ./Src/syscalls.d ./Src/syscalls.o ./Src/syscalls.su ./Src/sysmem.cyclo ./Src/sysmem.d ./Src/sysmem.o ./Src/sysmem.su ./Src/system_stm32f1xx.cyclo ./Src/system_stm32f1xx.d ./Src/system_stm32f1xx.o ./Src/system_stm32f1xx.su ./Src/tim.cyclo ./Src/tim.d ./Src/tim.o ./Src/tim.su ./Src/usart.cyclo ./Src/usart.d ./Src/usart.o ./Src/usart.su ./Src/v53a_map_profile.cyclo ./Src/v53a_map_profile.d ./Src/v53a_map_profile.o ./Src/v53a_map_profile.su ./Src/v53c1_route_executor.cyclo ./Src/v53c1_route_executor.d ./Src/v53c1_route_executor.o ./Src/v53c1_route_executor.su ./Src/v53c_fixed_course.cyclo ./Src/v53c_fixed_course.d ./Src/v53c_fixed_course.o ./Src/v53c_fixed_course.su ./Src/v53d1_gate.cyclo ./Src/v53d1_gate.d ./Src/v53d1_gate.o ./Src/v53d1_gate.su ./Src/wheel_speed_pi.cyclo ./Src/wheel_speed_pi.d ./Src/wheel_speed_pi.o ./Src/wheel_speed_pi.su

.PHONY: clean-Src

