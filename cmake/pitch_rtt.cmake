# 上 Pitch 调试采集。所有构建默认关闭。
# 可在当前构建目录通过 -DPITCH_RTT=ON 或 OFF 覆盖并保存设置。
option(PITCH_RTT "Trace upper pitch on RTT channel 0" OFF)

message(STATUS "Upper pitch RTT channel 0: ${PITCH_RTT}")
if(PITCH_RTT)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        diagnostics/pitch_rtt.c
        Middlewares/SEGGER_RTT/RTT/SEGGER_RTT.c)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        diagnostics Middlewares/SEGGER_RTT/RTT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE PITCH_RTT=1)
    set_source_files_properties(Middlewares/SEGGER_RTT/RTT/SEGGER_RTT.c
        PROPERTIES COMPILE_DEFINITIONS "BUFFER_SIZE_UP=16384;SEGGER_RTT_MODE_DEFAULT=SEGGER_RTT_MODE_NO_BLOCK_SKIP")
endif()
