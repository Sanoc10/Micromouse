################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (14.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/autodrive.c \
../Core/Src/calibration_storage.c \
../Core/Src/encoder.c \
../Core/Src/encoder_calibration.c \
../Core/Src/exploration.c \
../Core/Src/floodfill.c \
../Core/Src/front_alignment.c \
../Core/Src/gyro.c \
../Core/Src/ir_sensors.c \
../Core/Src/main.c \
../Core/Src/maze.c \
../Core/Src/micromouse.c \
../Core/Src/motion.c \
../Core/Src/motors.c \
../Core/Src/pose.c \
../Core/Src/route.c \
../Core/Src/slalom.c \
../Core/Src/stm32f1xx_hal_msp.c \
../Core/Src/stm32f1xx_it.c \
../Core/Src/syscalls.c \
../Core/Src/sysmem.c \
../Core/Src/system_stm32f1xx.c \
../Core/Src/telemetry.c \
../Core/Src/uart_commands.c \
../Core/Src/wall_detection.c 

OBJS += \
./Core/Src/autodrive.o \
./Core/Src/calibration_storage.o \
./Core/Src/encoder.o \
./Core/Src/encoder_calibration.o \
./Core/Src/exploration.o \
./Core/Src/floodfill.o \
./Core/Src/front_alignment.o \
./Core/Src/gyro.o \
./Core/Src/ir_sensors.o \
./Core/Src/main.o \
./Core/Src/maze.o \
./Core/Src/micromouse.o \
./Core/Src/motion.o \
./Core/Src/motors.o \
./Core/Src/pose.o \
./Core/Src/route.o \
./Core/Src/slalom.o \
./Core/Src/stm32f1xx_hal_msp.o \
./Core/Src/stm32f1xx_it.o \
./Core/Src/syscalls.o \
./Core/Src/sysmem.o \
./Core/Src/system_stm32f1xx.o \
./Core/Src/telemetry.o \
./Core/Src/uart_commands.o \
./Core/Src/wall_detection.o 

C_DEPS += \
./Core/Src/autodrive.d \
./Core/Src/calibration_storage.d \
./Core/Src/encoder.d \
./Core/Src/encoder_calibration.d \
./Core/Src/exploration.d \
./Core/Src/floodfill.d \
./Core/Src/front_alignment.d \
./Core/Src/gyro.d \
./Core/Src/ir_sensors.d \
./Core/Src/main.d \
./Core/Src/maze.d \
./Core/Src/micromouse.d \
./Core/Src/motion.d \
./Core/Src/motors.d \
./Core/Src/pose.d \
./Core/Src/route.d \
./Core/Src/slalom.d \
./Core/Src/stm32f1xx_hal_msp.d \
./Core/Src/stm32f1xx_it.d \
./Core/Src/syscalls.d \
./Core/Src/sysmem.d \
./Core/Src/system_stm32f1xx.d \
./Core/Src/telemetry.d \
./Core/Src/uart_commands.d \
./Core/Src/wall_detection.d 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/%.o Core/Src/%.su Core/Src/%.cyclo: ../Core/Src/%.c Core/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB -c -I../Core/Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc -I../Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F1xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Core-2f-Src

clean-Core-2f-Src:
	-$(RM) ./Core/Src/autodrive.cyclo ./Core/Src/autodrive.d ./Core/Src/autodrive.o ./Core/Src/autodrive.su ./Core/Src/calibration_storage.cyclo ./Core/Src/calibration_storage.d ./Core/Src/calibration_storage.o ./Core/Src/calibration_storage.su ./Core/Src/encoder.cyclo ./Core/Src/encoder.d ./Core/Src/encoder.o ./Core/Src/encoder.su ./Core/Src/encoder_calibration.cyclo ./Core/Src/encoder_calibration.d ./Core/Src/encoder_calibration.o ./Core/Src/encoder_calibration.su ./Core/Src/exploration.cyclo ./Core/Src/exploration.d ./Core/Src/exploration.o ./Core/Src/exploration.su ./Core/Src/floodfill.cyclo ./Core/Src/floodfill.d ./Core/Src/floodfill.o ./Core/Src/floodfill.su ./Core/Src/front_alignment.cyclo ./Core/Src/front_alignment.d ./Core/Src/front_alignment.o ./Core/Src/front_alignment.su ./Core/Src/gyro.cyclo ./Core/Src/gyro.d ./Core/Src/gyro.o ./Core/Src/gyro.su ./Core/Src/ir_sensors.cyclo ./Core/Src/ir_sensors.d ./Core/Src/ir_sensors.o ./Core/Src/ir_sensors.su ./Core/Src/main.cyclo ./Core/Src/main.d ./Core/Src/main.o ./Core/Src/main.su ./Core/Src/maze.cyclo ./Core/Src/maze.d ./Core/Src/maze.o ./Core/Src/maze.su ./Core/Src/micromouse.cyclo ./Core/Src/micromouse.d ./Core/Src/micromouse.o ./Core/Src/micromouse.su ./Core/Src/motion.cyclo ./Core/Src/motion.d ./Core/Src/motion.o ./Core/Src/motion.su ./Core/Src/motors.cyclo ./Core/Src/motors.d ./Core/Src/motors.o ./Core/Src/motors.su ./Core/Src/pose.cyclo ./Core/Src/pose.d ./Core/Src/pose.o ./Core/Src/pose.su ./Core/Src/route.cyclo ./Core/Src/route.d ./Core/Src/route.o ./Core/Src/route.su ./Core/Src/slalom.cyclo ./Core/Src/slalom.d ./Core/Src/slalom.o ./Core/Src/slalom.su ./Core/Src/stm32f1xx_hal_msp.cyclo ./Core/Src/stm32f1xx_hal_msp.d ./Core/Src/stm32f1xx_hal_msp.o ./Core/Src/stm32f1xx_hal_msp.su ./Core/Src/stm32f1xx_it.cyclo ./Core/Src/stm32f1xx_it.d ./Core/Src/stm32f1xx_it.o ./Core/Src/stm32f1xx_it.su ./Core/Src/syscalls.cyclo ./Core/Src/syscalls.d ./Core/Src/syscalls.o ./Core/Src/syscalls.su ./Core/Src/sysmem.cyclo ./Core/Src/sysmem.d ./Core/Src/sysmem.o ./Core/Src/sysmem.su ./Core/Src/system_stm32f1xx.cyclo ./Core/Src/system_stm32f1xx.d ./Core/Src/system_stm32f1xx.o ./Core/Src/system_stm32f1xx.su ./Core/Src/telemetry.cyclo ./Core/Src/telemetry.d ./Core/Src/telemetry.o ./Core/Src/telemetry.su ./Core/Src/uart_commands.cyclo ./Core/Src/uart_commands.d ./Core/Src/uart_commands.o ./Core/Src/uart_commands.su ./Core/Src/wall_detection.cyclo ./Core/Src/wall_detection.d ./Core/Src/wall_detection.o ./Core/Src/wall_detection.su

.PHONY: clean-Core-2f-Src

