cmake_minimum_required(VERSION 3.16)
set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_LIST_DIR}/cmake/arm-gcc.cmake")
project(car_stm32f407ve C ASM)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
add_executable(car_f407ve
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/gpio.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/usart.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/stm32f4xx_it.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/stm32f4xx_hal_msp.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/system_stm32f4xx.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Control/mecanum_chassis.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Control/Motor.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Control/nav.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_runtime.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_race.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/race_fsm.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/race_task_plan.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/race_ui.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_ring_align.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_pick_fsm.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_pick_motion.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_servo_key.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_square.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/app_stepper_openloop.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/App/display_nav.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_oled.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/app_imu.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_stepper.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_vbat.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/app_stepper_drive.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_ulog.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_d36_cmd.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_servo.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/bsp_uart_router.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware/vision.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/IMU20948/src/icm20948.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/IMU20948/src/imu_attitude.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/IMU20948/port/imu_port_stm32_hal.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f407xx.s"
)
set_target_properties(car_f407ve PROPERTIES SUFFIX ".elf")
target_include_directories(car_f407ve PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/Core/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS/Include"
    "${CMAKE_CURRENT_SOURCE_DIR}/Config"
    "${CMAKE_CURRENT_SOURCE_DIR}/Control"
    "${CMAKE_CURRENT_SOURCE_DIR}/App"
    "${CMAKE_CURRENT_SOURCE_DIR}/Hardware"
    "${CMAKE_CURRENT_SOURCE_DIR}/IMU20948/inc"
)
target_compile_definitions(car_f407ve PRIVATE USE_HAL_DRIVER STM32F407xx HSE_VALUE=8000000U)
set(ARCH -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
target_compile_options(car_f407ve PRIVATE ${ARCH} -ffunction-sections -fdata-sections
    $<$<COMPILE_LANGUAGE:C>:-Wall> $<$<COMPILE_LANGUAGE:C>:-Wextra>)
set(LD "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32f407ve.ld")
set_property(TARGET car_f407ve APPEND PROPERTY LINK_DEPENDS "${LD}")
target_link_options(car_f407ve PRIVATE ${ARCH} --specs=nosys.specs
    "-T${LD}" "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/car_f407ve.map,--cref,--gc-sections")
target_link_libraries(car_f407ve PRIVATE m)
get_filename_component(ARM_TOOLCHAIN_BIN "${CMAKE_C_COMPILER}" DIRECTORY)
find_program(ARM_SIZE arm-none-eabi-size HINTS "${ARM_TOOLCHAIN_BIN}")
find_program(ARM_OBJCOPY arm-none-eabi-objcopy HINTS "${ARM_TOOLCHAIN_BIN}")
if(NOT ARM_SIZE OR NOT ARM_OBJCOPY)
    message(FATAL_ERROR "ARM size/objcopy not found; select an installed compatible ARM toolchain")
endif()
add_custom_command(TARGET car_f407ve POST_BUILD
    COMMAND "${ARM_SIZE}" $<TARGET_FILE:car_f407ve>
    COMMAND "${ARM_OBJCOPY}" -O ihex $<TARGET_FILE:car_f407ve> "${CMAKE_CURRENT_BINARY_DIR}/car_f407ve.hex"
    COMMAND "${ARM_OBJCOPY}" -O binary $<TARGET_FILE:car_f407ve> "${CMAKE_CURRENT_BINARY_DIR}/car_f407ve.bin"
    VERBATIM)
