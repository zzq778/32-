# 通过 CMAKE_PROJECT_INCLUDE 加载，在原工程定义固件目标后接入 OLED。
function(add_decision_display)
    target_sources(v1.0 PRIVATE "${CMAKE_CURRENT_FUNCTION_LIST_DIR}/Display.c")
    target_link_options(v1.0 PRIVATE
        "LINKER:--wrap=Decision_Step"
        "LINKER:--wrap=HAL_UARTEx_ReceiveToIdle_DMA"
    )
endfunction()

cmake_language(DEFER CALL add_decision_display)
