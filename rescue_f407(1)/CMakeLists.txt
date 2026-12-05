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
set(CMAKE_PROJECT_NAME v1.0)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# test/ 只放台架和自检代码。生产固件默认不编译这些源文件。
option(BUILD_TESTS "Build test/ bench sources (off for production firmware)" OFF)
option(BUILD_HW_TEST "Build non-moving hardware-in-the-loop test sources" OFF)
option(BUILD_MOTOR_TEST "Build one-shot <=3 cm motor movement test sources" OFF)
option(BUILD_WHEEL_ZERO_TEST "Build one-shot single-wheel zero-stop test sources" OFF)

if(BUILD_ROUTE_TEST)
    message(FATAL_ERROR "BUILD_ROUTE_TEST was removed with the eight-point route")
endif()
if((BUILD_HW_TEST AND BUILD_MOTOR_TEST) OR
   (BUILD_HW_TEST AND BUILD_WHEEL_ZERO_TEST) OR
   (BUILD_MOTOR_TEST AND BUILD_WHEEL_ZERO_TEST))
    message(FATAL_ERROR "HW, motor and wheel-zero test entries are mutually exclusive")
endif()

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
    Hardware/servo/pwm_servo.c
    Hardware/servo/enclosure.c
    Core/comm/comm_nano.c
    Core/comm/uart_error.c
    Core/odom/local_odom.c
    Core/motion/motion_ctrl.c
    Core/vision/vision_view.c
    Core/mission/mission.c
    Board/board_motor.c
    Board/board_wheels.c
    Board/board_imu.c
    Hardware/IMU660RA/imu660ra_firmware.c
    Board/board_oled.c
    Board/board_i2c_irq.c
)

if(BUILD_TESTS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Hardware/OLED/OLED.c
        Hardware/X42S/X42S.c
        test/test_drivers.c
        test/test_servo.c
        test/test_motor_comm.c
        test/test_motor_broadcast.c
    )
endif()

if(BUILD_HW_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        test/test_new_hw.c
    )
endif()

if(BUILD_MOTOR_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        test/test_motor_small_move.c
    )
endif()

if(BUILD_WHEEL_ZERO_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        test/test_wheel_zero.c
    )
endif()

# 测试入口自带 main() 时，必须把生产 Core/Src/main.c 从目标里移除，
# 否则同一个 main 会出现重复定义。测试 main 只放在 test/ 下。
if(BUILD_HW_TEST OR BUILD_MOTOR_TEST OR BUILD_WHEEL_ZERO_TEST)
    get_target_property(_test_srcs ${CMAKE_PROJECT_NAME} SOURCES)
    list(FILTER _test_srcs EXCLUDE REGEX "/Core/Src/main\\.c$")
    set_target_properties(${CMAKE_PROJECT_NAME} PROPERTIES SOURCES "${_test_srcs}")
endif()

if(BUILD_HW_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE test/main_hw_test.c)
endif()

if(BUILD_MOTOR_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE test/main_motor_test.c)
endif()

if(BUILD_WHEEL_ZERO_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE test/main_wheel_zero_test.c)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Hardware/OLED
    Hardware/servo
    Hardware/X42S
    Core/comm
    Core/odom
    Core/motion
    Core/vision
    Core/mission
    Board
)

if(BUILD_TESTS OR BUILD_HW_TEST OR BUILD_MOTOR_TEST OR BUILD_WHEEL_ZERO_TEST)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE test)
endif()

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    m

    # Add user defined libraries
)
