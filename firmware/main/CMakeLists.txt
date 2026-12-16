# app 组件：core 与 port 都以源文件形式编进来，保持"主机可编译同一份 core"
idf_component_register(
    SRCS
        "app_main.c"
        "../core/proto.c"
        "../core/motion.c"
        "../core/safety.c"
        "../core/robot.c"
        "../core/commands.c"
        "../core/joint_table.c"
        "../port/hal_esp32.c"
    INCLUDE_DIRS
        "."
        "../core"
        "../port"
    REQUIRES
        driver
        esp_timer
)

# 如果工程里放了 ST 官方 ULD（components/vl53l1x），自动打开 ToF 支持
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../../components/vl53l1x")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE WALLE_HAVE_TOF=1)
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../../components/vl53l1x")
    target_link_libraries(${COMPONENT_LIB} PRIVATE vl53l1x)
endif()
