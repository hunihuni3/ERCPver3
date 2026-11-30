# Toolchain file: arm-none-eabi-gcc, by default the one bundled with STM32CubeIDE.
# Override with -DARM_GCC_BIN=<dir> or the ARM_GCC_BIN environment variable.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

if(NOT ARM_GCC_BIN)
  if(DEFINED ENV{ARM_GCC_BIN})
    set(ARM_GCC_BIN "$ENV{ARM_GCC_BIN}")
  else()
    file(GLOB _cube_gcc
      "C:/ST/STM32CubeIDE_*/STM32CubeIDE/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin")
    if(_cube_gcc)
      list(SORT _cube_gcc)
      list(GET _cube_gcc -1 ARM_GCC_BIN)
    endif()
  endif()
endif()
if(NOT ARM_GCC_BIN OR NOT EXISTS "${ARM_GCC_BIN}/arm-none-eabi-gcc.exe")
  message(FATAL_ERROR "arm-none-eabi-gcc not found. Set ARM_GCC_BIN to its bin directory.")
endif()
set(ARM_GCC_BIN "${ARM_GCC_BIN}" CACHE PATH "arm-none-eabi-gcc bin directory")
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ARM_GCC_BIN)

set(CMAKE_C_COMPILER   "${ARM_GCC_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_ASM_COMPILER "${ARM_GCC_BIN}/arm-none-eabi-gcc.exe")
set(CMAKE_OBJCOPY      "${ARM_GCC_BIN}/arm-none-eabi-objcopy.exe" CACHE FILEPATH "")
set(CMAKE_OBJDUMP      "${ARM_GCC_BIN}/arm-none-eabi-objdump.exe" CACHE FILEPATH "")
set(CMAKE_SIZE         "${ARM_GCC_BIN}/arm-none-eabi-size.exe"    CACHE FILEPATH "")
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
