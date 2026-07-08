################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../App/Src/app_can.c \
../App/Src/app_cli.c \
../App/Src/app_drive.c \
../App/Src/app_main.c \
../App/Src/app_pot.c \
../App/Src/app_throttle.c \
../App/Src/bsp_adc.c \
../App/Src/bsp_can.c \
../App/Src/bsp_drv8323.c \
../App/Src/bsp_flash.c \
../App/Src/bsp_pwm.c \
../App/Src/bsp_uart.c \
../App/Src/foc.c \
../App/Src/foc_commission.c \
../App/Src/foc_hall.c \
../App/Src/foc_speed.c \
../App/Src/motor.c \
../App/Src/persist.c \
../App/Src/protect.c \
../App/Src/scope.c \
../App/Src/sys.c 

OBJS += \
./App/Src/app_can.o \
./App/Src/app_cli.o \
./App/Src/app_drive.o \
./App/Src/app_main.o \
./App/Src/app_pot.o \
./App/Src/app_throttle.o \
./App/Src/bsp_adc.o \
./App/Src/bsp_can.o \
./App/Src/bsp_drv8323.o \
./App/Src/bsp_flash.o \
./App/Src/bsp_pwm.o \
./App/Src/bsp_uart.o \
./App/Src/foc.o \
./App/Src/foc_commission.o \
./App/Src/foc_hall.o \
./App/Src/foc_speed.o \
./App/Src/motor.o \
./App/Src/persist.o \
./App/Src/protect.o \
./App/Src/scope.o \
./App/Src/sys.o 

C_DEPS += \
./App/Src/app_can.d \
./App/Src/app_cli.d \
./App/Src/app_drive.d \
./App/Src/app_main.d \
./App/Src/app_pot.d \
./App/Src/app_throttle.d \
./App/Src/bsp_adc.d \
./App/Src/bsp_can.d \
./App/Src/bsp_drv8323.d \
./App/Src/bsp_flash.d \
./App/Src/bsp_pwm.d \
./App/Src/bsp_uart.d \
./App/Src/foc.d \
./App/Src/foc_commission.d \
./App/Src/foc_hall.d \
./App/Src/foc_speed.d \
./App/Src/motor.d \
./App/Src/persist.d \
./App/Src/protect.d \
./App/Src/scope.d \
./App/Src/sys.d 


# Each subdirectory must supply rules for building sources it contributes
App/Src/%.o App/Src/%.su App/Src/%.cyclo: ../App/Src/%.c App/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G473xx -c -I../App/Inc -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-App-2f-Src

clean-App-2f-Src:
	-$(RM) ./App/Src/app_can.cyclo ./App/Src/app_can.d ./App/Src/app_can.o ./App/Src/app_can.su ./App/Src/app_cli.cyclo ./App/Src/app_cli.d ./App/Src/app_cli.o ./App/Src/app_cli.su ./App/Src/app_drive.cyclo ./App/Src/app_drive.d ./App/Src/app_drive.o ./App/Src/app_drive.su ./App/Src/app_main.cyclo ./App/Src/app_main.d ./App/Src/app_main.o ./App/Src/app_main.su ./App/Src/app_pot.cyclo ./App/Src/app_pot.d ./App/Src/app_pot.o ./App/Src/app_pot.su ./App/Src/app_throttle.cyclo ./App/Src/app_throttle.d ./App/Src/app_throttle.o ./App/Src/app_throttle.su ./App/Src/bsp_adc.cyclo ./App/Src/bsp_adc.d ./App/Src/bsp_adc.o ./App/Src/bsp_adc.su ./App/Src/bsp_can.cyclo ./App/Src/bsp_can.d ./App/Src/bsp_can.o ./App/Src/bsp_can.su ./App/Src/bsp_drv8323.cyclo ./App/Src/bsp_drv8323.d ./App/Src/bsp_drv8323.o ./App/Src/bsp_drv8323.su ./App/Src/bsp_flash.cyclo ./App/Src/bsp_flash.d ./App/Src/bsp_flash.o ./App/Src/bsp_flash.su ./App/Src/bsp_pwm.cyclo ./App/Src/bsp_pwm.d ./App/Src/bsp_pwm.o ./App/Src/bsp_pwm.su ./App/Src/bsp_uart.cyclo ./App/Src/bsp_uart.d ./App/Src/bsp_uart.o ./App/Src/bsp_uart.su ./App/Src/foc.cyclo ./App/Src/foc.d ./App/Src/foc.o ./App/Src/foc.su ./App/Src/foc_commission.cyclo ./App/Src/foc_commission.d ./App/Src/foc_commission.o ./App/Src/foc_commission.su ./App/Src/foc_hall.cyclo ./App/Src/foc_hall.d ./App/Src/foc_hall.o ./App/Src/foc_hall.su ./App/Src/foc_speed.cyclo ./App/Src/foc_speed.d ./App/Src/foc_speed.o ./App/Src/foc_speed.su ./App/Src/motor.cyclo ./App/Src/motor.d ./App/Src/motor.o ./App/Src/motor.su ./App/Src/persist.cyclo ./App/Src/persist.d ./App/Src/persist.o ./App/Src/persist.su ./App/Src/protect.cyclo ./App/Src/protect.d ./App/Src/protect.o ./App/Src/protect.su ./App/Src/scope.cyclo ./App/Src/scope.d ./App/Src/scope.o ./App/Src/scope.su ./App/Src/sys.cyclo ./App/Src/sys.d ./App/Src/sys.o ./App/Src/sys.su

.PHONY: clean-App-2f-Src

