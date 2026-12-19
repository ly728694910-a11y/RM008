cmake_minimum_required(VERSION 3.22)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(RM_007 LANGUAGES C ASM)

add_executable(${PROJECT_NAME})
add_subdirectory(cmake/stm32cubemx)
target_sources(${PROJECT_NAME} PRIVATE
    App/Src/app_tasks.c
    App/Src/app_imu.c
    App/Src/lqr.c
    App/Src/leg_height.c
    App/Src/vmc.c
    App/Src/align_log.c
    App/Src/can_tx.c
    App/Src/motor_ctrl.c
    App/Src/wheel_ctrl.c
    App/Src/motor_scan.c
    App/Src/motor_torque.c
    BSP/Src/bsp_can.c
    BSP/Src/bsp_m3508.c
    BSP/Src/bsp_rc.c
    BSP/Src/bsp_imu.c
    BSP/Src/bsp_usart.c
)
target_include_directories(${PROJECT_NAME} PRIVATE
    App/Inc
    BSP/Inc
)
target_link_libraries(${PROJECT_NAME} stm32cubemx)

set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY
    LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/STM32F427XX_FLASH.ld"
)
set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY
    ADDITIONAL_CLEAN_FILES "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.map"
)

set(firmware_bin "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin")
set(firmware_hex "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex")
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    BYPRODUCTS "${firmware_bin}" "${firmware_hex}"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>" "${firmware_bin}"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${firmware_hex}"
    VERBATIM
)
