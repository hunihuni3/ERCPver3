# PINTA-E firmware for the two new boards (no CubeMX, hand-written init).
#   BOARD=slave   motor controller v2  (green, STM32F446VET6)  -> slave.elf / slave.hex
#   BOARD=master  control box v1       (red,   STM32F446ZET6)  -> master.elf / master.hex
# Use the presets: cmake --preset slave-release && cmake --build --preset slave-release
cmake_minimum_required(VERSION 3.22)
project(pinta_firmware C ASM)

set(BOARD "slave" CACHE STRING "Board to build: slave or master")
set_property(CACHE BOARD PROPERTY STRINGS slave master)
if(NOT BOARD STREQUAL "slave" AND NOT BOARD STREQUAL "master")
  message(FATAL_ERROR "BOARD must be 'slave' or 'master'")
endif()

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
set(BASE_FLAGS ${MCU_FLAGS} -ffunction-sections -fdata-sections -fno-common -g3)
# Flags for our own code only (the vendor HAL is built without -Werror).
set(OWN_FLAGS -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wfloat-conversion
              -ffp-contract=off -fno-math-errno -fstack-usage)

add_compile_definitions(STM32F446xx USE_HAL_DRIVER)
set(CMAKE_C_FLAGS_RELEASE "-O2")
set(CMAKE_C_FLAGS_DEBUG   "-Og")
set(CMAKE_ASM_FLAGS_RELEASE "")
set(CMAKE_ASM_FLAGS_DEBUG   "")

# ---- vendor HAL (unchanged Drivers/ folder) ---------------------------------
set(HAL_DIR ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver)
set(HAL_SRC
  ${HAL_DIR}/Src/stm32f4xx_hal.c
  ${HAL_DIR}/Src/stm32f4xx_hal_cortex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_rcc.c
  ${HAL_DIR}/Src/stm32f4xx_hal_rcc_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_gpio.c
  ${HAL_DIR}/Src/stm32f4xx_hal_pwr.c
  ${HAL_DIR}/Src/stm32f4xx_hal_pwr_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_flash.c
  ${HAL_DIR}/Src/stm32f4xx_hal_flash_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_dma.c
  ${HAL_DIR}/Src/stm32f4xx_hal_tim.c
  ${HAL_DIR}/Src/stm32f4xx_hal_tim_ex.c
  ${HAL_DIR}/Src/stm32f4xx_hal_uart.c
  ${HAL_DIR}/Src/stm32f4xx_hal_adc.c
  ${HAL_DIR}/Src/stm32f4xx_hal_adc_ex.c)
set(HAL_INC
  ${CMAKE_SOURCE_DIR}/common/inc
  ${HAL_DIR}/Inc
  ${HAL_DIR}/Inc/Legacy
  ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
  ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include)
add_library(hal_f446 OBJECT ${HAL_SRC})
target_include_directories(hal_f446 PUBLIC ${HAL_INC})
target_compile_options(hal_f446 PRIVATE ${BASE_FLAGS})

# ---- code shared by both boards ---------------------------------------------
set(COMMON_SRC
  common/startup/startup_stm32f446xx.s
  common/startup/system_stm32f4xx.c
  common/startup/syscalls.c
  common/startup/sysmem.c
  common/bsp/clock.c
  common/bsp/gpio_table.c
  common/bsp/wdg.c
  common/bsp/fault.c
  common/bsp/console.c
  common/proto/crc16.c
  common/proto/proto.c)
set(COMMON_INC common/inc common/bsp common/proto)

if(BOARD STREQUAL "slave")
  set(APP_SRC
    common/tmc/tmc_uart.c
    slave/board/board.c
    slave/cfg/axis_config.c
    slave/drv/step_engine.c
    slave/drv/step_isr.c
    slave/drv/hw_target.c
    slave/drv/enc.c
    slave/drv/tmc2209.c
    slave/drv/tmc_phy.c
    slave/drv/rs485_slave.c
    slave/motion/motion_core.c
    slave/motion/manual.c
    slave/motion/home_m12.c
    slave/motion/home_m3.c
    slave/motion/feeder.c
    slave/motion/linkmon.c
    slave/motion/supervisor.c
    slave/app/main.c
    slave/app/events.c
    slave/app/console_cmds.c)
  set(APP_INC common/tmc slave/board slave/cfg slave/drv slave/motion slave/app)
  # Step generation and motion math run in timer interrupts: always optimised,
  # whatever the build type, so interrupt time does not depend on the preset.
  set(HOT_SRC
    slave/drv/step_engine.c slave/drv/step_isr.c slave/drv/tmc_phy.c slave/drv/enc.c
    slave/drv/rs485_slave.c slave/drv/hw_target.c
    slave/motion/motion_core.c slave/motion/manual.c slave/motion/home_m12.c
    slave/motion/home_m3.c slave/motion/feeder.c slave/motion/linkmon.c
    slave/motion/supervisor.c common/proto/proto.c common/proto/crc16.c)
  # The 150 kHz interrupt must never touch the FPU.
  set(NOFPU_SRC slave/drv/step_engine.c slave/drv/step_isr.c slave/drv/tmc_phy.c)
else()
  set(APP_SRC
    master/board/board.c
    master/drv/quad_soft.c
    master/drv/inputs.c
    master/drv/rs485_master.c
    master/app/main.c)
  set(APP_INC master/board master/drv master/app)
  set(HOT_SRC master/drv/quad_soft.c master/drv/inputs.c master/drv/rs485_master.c
              common/proto/proto.c common/proto/crc16.c)
  set(NOFPU_SRC master/drv/quad_soft.c)
endif()

add_executable(${BOARD} ${COMMON_SRC} ${APP_SRC} $<TARGET_OBJECTS:hal_f446>)
set_target_properties(${BOARD} PROPERTIES SUFFIX ".elf")
target_include_directories(${BOARD} PRIVATE ${HAL_INC} ${COMMON_INC} ${APP_INC})
target_compile_options(${BOARD} PRIVATE ${BASE_FLAGS} $<$<COMPILE_LANGUAGE:C>:${OWN_FLAGS}>)
string(TOUPPER ${BOARD} BOARD_UPPER)
target_compile_definitions(${BOARD} PRIVATE BOARD_${BOARD_UPPER}=1)
set_source_files_properties(${HOT_SRC} PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties(${NOFPU_SRC} PROPERTIES COMPILE_OPTIONS "-O2;-mgeneral-regs-only")
# Vendor startup helpers: keep them out of our warning policy.
set_source_files_properties(common/startup/system_stm32f4xx.c common/startup/syscalls.c
  common/startup/sysmem.c PROPERTIES COMPILE_OPTIONS "-w")

set(LD_SCRIPT ${CMAKE_SOURCE_DIR}/common/ld/STM32F446xE_FLASH.ld)
target_link_options(${BOARD} PRIVATE ${MCU_FLAGS} -T${LD_SCRIPT}
  --specs=nano.specs --specs=nosys.specs
  -Wl,--gc-sections -Wl,-Map=${CMAKE_BINARY_DIR}/${BOARD}.map -Wl,--print-memory-usage
  -Wl,--no-warn-rwx-segments)
target_link_libraries(${BOARD} PRIVATE c m)
set_property(TARGET ${BOARD} PROPERTY LINK_DEPENDS ${LD_SCRIPT})

add_custom_command(TARGET ${BOARD} POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${BOARD}> ${CMAKE_BINARY_DIR}/${BOARD}.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${BOARD}>
  COMMENT "Creating ${BOARD}.hex")
