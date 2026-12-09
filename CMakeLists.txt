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

# Both the robot and the glove are Pico W boards (RP2040), so one build folder
# makes both images: build/robot.uf2 and build/glove.uf2.
set(PICO_BOARD pico_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(robot_companion C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

# ---- Glove ------------------------------------------------------------------
add_executable(glove
    glove/main.c
    glove/imu.c
    glove/buttons.c
    glove/gesture.c
    glove/wireless.c
)
target_include_directories(glove PRIVATE glove common)
# Fixed address on the robot's network, so the robot needs no DHCP server.
target_compile_definitions(glove PRIVATE
    "CYW43_DEFAULT_IP_STA_ADDRESS=LWIP_MAKEU32(192, 168, 4, 2)"
    "CYW43_DEFAULT_IP_STA_GATEWAY=LWIP_MAKEU32(192, 168, 4, 1)"
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000)
target_link_libraries(glove PRIVATE pico_stdlib pico_cyw43_arch_lwip_threadsafe_background
    hardware_i2c m)
pico_enable_stdio_usb(glove 1)
pico_enable_stdio_uart(glove 0)
pico_add_extra_outputs(glove)

# ---- Bridge -----------------------------------------------------------------
# A Pico W on the laptop's USB that relays the robot's serial console over Wi-Fi.
add_executable(bridge bridge/main.c)
target_include_directories(bridge PRIVATE common)
target_compile_definitions(bridge PRIVATE
    "CYW43_DEFAULT_IP_STA_ADDRESS=LWIP_MAKEU32(192, 168, 4, 3)"
    "CYW43_DEFAULT_IP_STA_GATEWAY=LWIP_MAKEU32(192, 168, 4, 1)")
target_link_libraries(bridge PRIVATE pico_stdlib pico_cyw43_arch_lwip_threadsafe_background)
pico_enable_stdio_usb(bridge 1)
pico_enable_stdio_uart(bridge 0)
pico_add_extra_outputs(bridge)

# ---- Robot ------------------------------------------------------------------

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
    robot/idle.c
    robot/homing.c
    robot/safety.c
    robot/tuning.c
    robot/tuning_store.c
    robot/ota.c
    robot/distance.c
    robot/wireless.c
)
target_include_directories(robot PRIVATE robot common)
# Rebuild main.c whenever any robot source changes, so `version` shows the
# image's real build time.
get_target_property(robot_sources robot SOURCES)
list(REMOVE_ITEM robot_sources robot/main.c)
list(TRANSFORM robot_sources PREPEND ${CMAKE_CURRENT_LIST_DIR}/)
set_source_files_properties(robot/main.c PROPERTIES OBJECT_DEPENDS
    "${robot_sources};${CMAKE_CURRENT_LIST_DIR}/robot/config.h;${CMAKE_CURRENT_LIST_DIR}/common/protocol.h")
pico_add_linker_script_override_path(robot ${CMAKE_CURRENT_LIST_DIR}/robot FILES pico_flash_region.ld)
pico_generate_pio_header(robot ${CMAKE_CURRENT_LIST_DIR}/robot/quadrature_encoder.pio)
target_link_libraries(robot PRIVATE pico_stdlib pico_multicore hardware_spi
    hardware_i2c hardware_pwm hardware_pio hardware_watchdog hardware_flash pico_flash
    pico_cyw43_arch_lwip_threadsafe_background m)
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
target_compile_definitions(distance_check PRIVATE DISTANCE_I2C_HZ=100000u DISTANCE_TRACE_I2C=1)
pico_enable_stdio_usb(distance_check 1)
pico_enable_stdio_uart(distance_check 0)
pico_add_extra_outputs(distance_check)

add_executable(motor_check EXCLUDE_FROM_ALL
    robot/motor_check.c
    robot/motor.c
    robot/encoder.c
)
target_include_directories(motor_check PRIVATE robot)
pico_generate_pio_header(motor_check ${CMAKE_CURRENT_LIST_DIR}/robot/quadrature_encoder.pio)
target_link_libraries(motor_check PRIVATE pico_stdlib hardware_pwm hardware_pio m)
pico_enable_stdio_usb(motor_check 1)
pico_enable_stdio_uart(motor_check 0)
pico_add_extra_outputs(motor_check)

add_executable(motor_sweep EXCLUDE_FROM_ALL
    robot/motor_sweep.c
    robot/motor.c
    robot/encoder.c
)
target_include_directories(motor_sweep PRIVATE robot)
pico_generate_pio_header(motor_sweep ${CMAKE_CURRENT_LIST_DIR}/robot/quadrature_encoder.pio)
target_compile_definitions(motor_sweep PRIVATE MAX_DUTY=1.0f)
target_link_libraries(motor_sweep PRIVATE pico_stdlib hardware_pwm hardware_pio m)
pico_enable_stdio_usb(motor_sweep 1)
pico_enable_stdio_uart(motor_sweep 0)
pico_add_extra_outputs(motor_sweep)

add_executable(motor_position EXCLUDE_FROM_ALL
    robot/motor_position.c
    robot/motor.c
    robot/encoder.c
)
target_include_directories(motor_position PRIVATE robot)
pico_generate_pio_header(motor_position ${CMAKE_CURRENT_LIST_DIR}/robot/quadrature_encoder.pio)
target_link_libraries(motor_position PRIVATE pico_stdlib hardware_pwm hardware_pio m)
pico_enable_stdio_usb(motor_position 1)
pico_enable_stdio_uart(motor_position 0)
pico_add_extra_outputs(motor_position)

add_executable(imu_check EXCLUDE_FROM_ALL
    robot/imu_check.c
    robot/imu.c
)
target_link_libraries(imu_check PRIVATE pico_stdlib hardware_spi)
pico_enable_stdio_usb(imu_check 1)
pico_enable_stdio_uart(imu_check 0)
pico_add_extra_outputs(imu_check)

# Combined checks: 1 = IMU + ToF, 2 = + OLED, 3 = + motors and encoders.
foreach(stage 1 2 3)
    set(name system_check_${stage})
    add_executable(${name} EXCLUDE_FROM_ALL
        robot/system_check.c robot/imu.c robot/distance.c
        robot/display.c robot/eyes.c robot/motor.c robot/encoder.c)
    target_include_directories(${name} PRIVATE robot)
    target_compile_definitions(${name} PRIVATE CHECK_STAGE=${stage})
    pico_generate_pio_header(${name} ${CMAKE_CURRENT_LIST_DIR}/robot/quadrature_encoder.pio)
    target_link_libraries(${name} PRIVATE pico_stdlib hardware_spi hardware_i2c
        hardware_pwm hardware_pio m)
    pico_enable_stdio_usb(${name} 1)
    pico_enable_stdio_uart(${name} 0)
    pico_add_extra_outputs(${name})
endforeach()
