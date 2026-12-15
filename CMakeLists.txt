# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(Robot_lau_kinh_code C CXX ASM)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable
add_executable(Robot_lau_kinh_code
    src/main.c
    src/hardware/limit_switch.c
    src/hardware/motor.c
    src/hardware/pressure_sensor.c
    src/hardware/pressure_sensor_adc.c
    src/hardware/robot_init.c
    src/hardware/encoder.c
    src/hardware/imu_bmi088.c
    src/control/pid.c
    src/control/cmd_control.c
    src/control/nrf24l01.c
    src/control/uart_pizero.c
    src/control/pio_i2c.c
    # Đường dẫn đúng theo thư mục thực tế lib/bmi08x:
    lib/bmi08x/bmi08a.c
    lib/bmi08x/bmi08g.c
    lib/bmi08x/bmi08xa.c
)

pico_set_program_name(Robot_lau_kinh_code "Robot_lau_kinh_code")
pico_set_program_version(Robot_lau_kinh_code "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(Robot_lau_kinh_code 0)
pico_enable_stdio_usb(Robot_lau_kinh_code 1)

# KHAI BÁO CÁC ĐƯỜNG DẪN TÌM KIẾM FILE HEADER (.H)
target_include_directories(Robot_lau_kinh_code PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/include
    ${CMAKE_CURRENT_LIST_DIR}/include/control
    ${CMAKE_CURRENT_LIST_DIR}/include/hardware
    ${CMAKE_CURRENT_LIST_DIR}/lib
    ${CMAKE_CURRENT_LIST_DIR}/lib/bmi08x
)

# LIÊN KẾT TẤT CẢ NGOẠI VI PICO SDK VÀ TOÁN HỌC
target_link_libraries(Robot_lau_kinh_code 
    pico_stdlib
    pico_multicore
    hardware_spi
    hardware_i2c
    hardware_pwm
    hardware_gpio
    hardware_timer
    hardware_clocks
    hardware_uart
    hardware_adc
    hardware_pio
)

pico_add_extra_outputs(Robot_lau_kinh_code)
pico_generate_pio_header(Robot_lau_kinh_code ${CMAKE_CURRENT_LIST_DIR}/i2c.pio)
# 1. Bật giao tiếp USB CDC (tạo cổng COM ảo để nhận tín hiệu reset 1200 baud)
pico_enable_stdio_usb(Robot_lau_kinh_code 1)

# 2. Bật sẵn cờ tự động nhảy vào chế độ BOOTSEL khi cổng COM bị mở ở 1200 baud (mặc định đã bật khi có stdio_usb, thêm rõ để chắc chắn)
target_compile_definitions(Robot_lau_kinh_code PRIVATE PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=1)