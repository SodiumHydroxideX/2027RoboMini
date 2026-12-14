cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME 2027RoboMini)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

option(ROBOMINI_AUTO_WHEEL_TEST "Build the bench firmware that spins all four wheels on boot" OFF)
option(ROBOMINI_J4_TEST "Isolate the physical left rear wheel on J4 for manual testing" OFF)
option(ROBOMINI_J4_LOOP "Run the HAL J4 forward/reverse bench test automatically on boot" OFF)
set(ROBOMINI_OTA_SLOT "" CACHE STRING "A or B for the wireless updater, empty for legacy SWD builds")
if(NOT ROBOMINI_OTA_SLOT STREQUAL "")
    if(ROBOMINI_AUTO_WHEEL_TEST OR ROBOMINI_J4_TEST OR ROBOMINI_J4_LOOP)
        message(FATAL_ERROR "OTA is limited to the normal remote control firmware")
    endif()
    if(ROBOMINI_OTA_SLOT STREQUAL "A")
        set(ota_offset 0x4200)
    elseif(ROBOMINI_OTA_SLOT STREQUAL "B")
        set(ota_offset 0x20200)
    else()
        message(FATAL_ERROR "Unknown OTA slot")
    endif()
    string(PREPEND CMAKE_EXE_LINKER_FLAGS "-Wl,--defsym=__ota_offset=${ota_offset} ")
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ROBOMINI_OTA VECT_TAB_OFFSET=${ota_offset})
    target_compile_definitions(STM32_Drivers PRIVATE USER_VECT_TAB_ADDRESS VECT_TAB_OFFSET=${ota_offset})
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE Peripherals/OTA)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Peripherals/OTA/ota.c Peripherals/OTA/image.c)
endif()
if((ROBOMINI_J4_TEST AND ROBOMINI_J4_LOOP) OR
   (ROBOMINI_AUTO_WHEEL_TEST AND (ROBOMINI_J4_TEST OR ROBOMINI_J4_LOOP)))
    message(FATAL_ERROR "Select only one wheel test mode")
endif()
if(ROBOMINI_J4_TEST OR ROBOMINI_J4_LOOP)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Peripherals/Chassis/j4_test.c)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Peripherals/Chassis/chassis.c
        Peripherals/Chassis/control.c
        Peripherals/Chassis/pid_store.c
    )
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Peripherals/OLED/oled.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
    Peripherals/UART_CMD/cmd.c
    Peripherals/Gyro/CY-Z.c
    Peripherals/Gyro/CY-Z_driver.c
    Peripherals/Gyro/CY-Z_protocol.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Peripherals/Chassis
    Peripherals/OLED
    Peripherals/UART_CMD
    Peripherals/Gyro
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    HAL_I2C_MODULE_ENABLED
    $<$<BOOL:${ROBOMINI_AUTO_WHEEL_TEST}>:ROBOMINI_AUTO_WHEEL_TEST>
    $<$<BOOL:${ROBOMINI_J4_LOOP}>:ROBOMINI_J4_LOOP>
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 1. 强制确保输出文件后缀为 .elf （通常交叉编译工具链默认就是，写上更保险）
set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SUFFIX ".elf")

# 2. 编译完成后，自动调用 objcopy 生成 .hex 和 .bin 文件
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating .hex and .bin files"
)

# Standalone J4 bench test. Build explicitly with --target j4_minimal.
add_executable(j4_minimal EXCLUDE_FROM_ALL
    startup_stm32f407xx.s
    Core/Src/system_stm32f4xx.c
    Peripherals/Chassis/j4_minimal.c
)
target_compile_definitions(j4_minimal PRIVATE STM32F407xx)
target_include_directories(j4_minimal PRIVATE
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
)
target_link_options(j4_minimal PRIVATE -Wl,-Map=j4_minimal.map)
set_target_properties(j4_minimal PROPERTIES SUFFIX ".elf")
add_custom_command(TARGET j4_minimal POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:j4_minimal> j4_minimal.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:j4_minimal> j4_minimal.bin
    BYPRODUCTS j4_minimal.hex j4_minimal.bin j4_minimal.map
    VERBATIM
)
