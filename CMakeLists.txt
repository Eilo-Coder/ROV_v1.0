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
set(CMAKE_PROJECT_NAME ROV_v1.0)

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

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # ---------------- Application：应用层 ----------------
    Application/Src/app_init.c
    Application/Src/app_rov.c
    Application/Src/tasks/imu_task.c
    Application/Src/tasks/pressure_task.c
    Application/Src/tasks/move_task.c
    Application/Src/tasks/control_task.c
    Application/Src/tasks/remote_task.c
    Application/Src/tasks/host_task.c
    Application/Src/tasks/servo_task.c
    Application/Src/tasks/led_task.c
    Application/Src/tasks/ledout_task.c
    Application/Src/tasks/ano_receive_task.c
    Application/Src/tasks/ano_write_task.c
    Application/Src/tasks/ano_send_task.c
    Application/Src/tasks/net_send_task.c

    # ---------------- BSP：板级驱动 ----------------
    BSP/Src/bsp.c
    BSP/Src/bsp_gpio.c
    BSP/Src/bsp_adc.c
    BSP/Src/bsp_pwm.c
    BSP/Src/bsp_spi.c
    BSP/Src/bsp_uart.c
    BSP/Src/bsp_can.c
    BSP/Src/bsp_dwt.c

    # ---------------- Components：算法与设备（迁移到位后放开） ----------------
    # Components/Algorithm/Src/PID.c
    # Components/Algorithm/Src/Ramp.c
    # Components/Algorithm/Src/Quaternion.c
    # Components/Algorithm/Src/Kalman_Filter.c
    Components/Algorithm/Src/LPF.c
    Components/Algorithm/Src/Attitude.c
    # Components/Algorithm/Src/RLS.c
    # Components/Algorithm/Src/CRC.c
    # Components/Device/Src/Bmi088.c
    Components/Device/Src/Bmi088.c
    Components/Device/Src/Remote_Control.c
     Components/Device/Src/MiniPC.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Application/Inc
    Application/Inc/tasks
    BSP/Inc
    Components/Algorithm/Inc
    Components/Device/Inc
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    # m = 数学库。Attitude.c 用到 sqrtf / atan2f / fabsf，不链接会 undefined reference。
    m

    # Add user defined libraries
)
