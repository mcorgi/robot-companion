cmake_minimum_required(VERSION 3.13)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME "$ENV{USERPROFILE}")
else()
    set(USERHOME "$ENV{HOME}")
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode "${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake")
if (EXISTS "${picoVscode}")
    include("${picoVscode}")
endif()
# ====================================================================================

set(PICO_BOARD pico2_w CACHE STRING "Target Pico board")
include(pico_sdk_import.cmake)

project(robot C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

add_executable(robot
    robot/main.c
    robot/display.c
    robot/eyes.c
    robot/imu.c
    robot/estimator.c
    robot/motor.c
    robot/encoder.c
    robot/balance.c
    robot/behavior.c
    robot/safety.c
    robot/distance.c
)
target_link_libraries(robot PRIVATE pico_stdlib pico_multicore hardware_spi
    hardware_i2c hardware_pwm hardware_watchdog m)
# A connected terminal that stops reading must not delay range polling.
target_compile_definitions(robot PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)
pico_enable_stdio_usb(robot 1)
pico_enable_stdio_uart(robot 0)
pico_add_extra_outputs(robot)

add_executable(eyes_demo EXCLUDE_FROM_ALL robot/eyes_demo.c robot/display.c robot/eyes.c)
target_link_libraries(eyes_demo PRIVATE pico_stdlib hardware_spi)
pico_add_extra_outputs(eyes_demo)

add_executable(oled_check EXCLUDE_FROM_ALL
    robot/oled_check.c
    robot/display.c
)
target_compile_definitions(oled_check PRIVATE OLED_DIAGNOSTIC OLED_SPI_HZ=1000000u)
target_link_libraries(oled_check PRIVATE pico_stdlib hardware_spi)
if(PICO_CYW43_SUPPORTED)
    target_link_libraries(oled_check PRIVATE pico_cyw43_arch_none)
endif()
pico_enable_stdio_usb(oled_check 1)
pico_enable_stdio_uart(oled_check 0)
pico_add_extra_outputs(oled_check)

add_executable(distance_check EXCLUDE_FROM_ALL
    robot/distance_check.c
    robot/distance.c
)
target_link_libraries(distance_check PRIVATE pico_stdlib hardware_i2c)
pico_enable_stdio_usb(distance_check 1)
pico_enable_stdio_uart(distance_check 0)
pico_add_extra_outputs(distance_check)

add_executable(imu_check EXCLUDE_FROM_ALL
    robot/imu_check.c
    robot/imu.c
)
target_link_libraries(imu_check PRIVATE pico_stdlib hardware_i2c)
pico_enable_stdio_usb(imu_check 1)
pico_enable_stdio_uart(imu_check 0)
pico_add_extra_outputs(imu_check)
