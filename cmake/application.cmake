# 手工维护的应用层清单，与 CubeMX 生成文件分离。
set(JOINT_CAN_NODE_ID "1" CACHE STRING "电机板 CAN 节点号，范围 1 到 63")
if(NOT JOINT_CAN_NODE_ID MATCHES "^[1-9][0-9]*$" OR JOINT_CAN_NODE_ID GREATER 63)
    message(FATAL_ERROR "JOINT_CAN_NODE_ID 必须是 1 到 63 的整数")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE APP_CAN_NODE_ID=${JOINT_CAN_NODE_ID})
set(APP_MODULES
    BSP/ADC BSP/PWM BSP/I2C BSP/FDCAN BSP/CORDIC BSP/CRC BSP/FMAC BSP/System
    Device/MT6701QT Device/CurrentSense Device/MotorPower Device/RemoteHost
    Modules/Algorithm Modules/Protocol Public/Common Public/Config Tasks
)
foreach(module IN LISTS APP_MODULES)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/${module}/Inc)
endforeach()
set(APP_SOURCES
    BSP/ADC/Src/bsp_adc.c
    BSP/PWM/Src/bsp_pwm.c
    BSP/I2C/Src/bsp_i2c.c
    BSP/FDCAN/Src/bsp_fdcan.c
    BSP/CORDIC/Src/bsp_cordic.c
    BSP/CRC/Src/bsp_crc.c
    BSP/FMAC/Src/bsp_fmac.c
    BSP/System/Src/bsp_system.c
    BSP/System/Src/bsp_random.c
    Device/MT6701QT/Src/mt6701qt.c
    Device/CurrentSense/Src/current_sense.c
    Device/MotorPower/Src/motor_power.c
    Modules/Algorithm/Src/pid.c
    Modules/Algorithm/Src/motor_math.c
    Modules/Algorithm/Src/motor_control.c
    Modules/Protocol/Src/host_protocol.c
    Device/RemoteHost/Src/remote_host.c
    Public/Config/Src/motor_config.c
    Tasks/Src/control_exchange.c
    Tasks/Src/control_fast.c
    Tasks/Src/tasks.c
    Tasks/Src/task_encoder.c
    Tasks/Src/task_supervisor.c
    Tasks/Src/task_comm.c
    Tasks/Src/task_monitor.c
)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${APP_SOURCES})
set_source_files_properties(${APP_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wextra;-Werror;-Wdouble-promotion")
# 仅快环相关文件优先速度。保留非有限数检查，平方根无需设置 errno。
set_property(SOURCE
    BSP/ADC/Src/bsp_adc.c BSP/PWM/Src/bsp_pwm.c BSP/System/Src/bsp_system.c
    BSP/CORDIC/Src/bsp_cordic.c Device/CurrentSense/Src/current_sense.c
    Device/MotorPower/Src/motor_power.c Tasks/Src/control_exchange.c Tasks/Src/control_fast.c
    Modules/Algorithm/Src/motor_control.c Modules/Algorithm/Src/motor_math.c Modules/Algorithm/Src/pid.c
    APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Release>:-O3>" "$<$<CONFIG:Release>:-fno-math-errno>")
# 为 Release 保留快环模块的调试类型，便于直接观察统计结构。
set_property(SOURCE Tasks/Src/control_fast.c APPEND PROPERTY COMPILE_OPTIONS "$<$<CONFIG:Release>:-g>")

# 链接布局和审计规则改变后必须重新链接，不能继续使用旧的 ELF。
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)
set_property(TARGET ${CMAKE_PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_SOURCE_DIR}/STM32G474XX_FLASH.ld"
    "${CMAKE_SOURCE_DIR}/tools/check_ccm.py"
)
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tools/check_ccm.py"
        "$<TARGET_FILE:${CMAKE_PROJECT_NAME}>" --objdump "${CMAKE_OBJDUMP}" --nm "${CMAKE_NM}"
        --report "${CMAKE_CURRENT_BINARY_DIR}/ccm_audit.json"
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
    BYPRODUCTS "${CMAKE_CURRENT_BINARY_DIR}/ccm_audit.json"
    COMMENT "审计 CCM 依赖与 SRAM 布局，生成固件 HEX/BIN 并统计内存用量"
    VERBATIM
)
