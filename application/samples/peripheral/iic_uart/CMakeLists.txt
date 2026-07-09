if(CONFIG_SAMPLE_SUPPORT_IIC_UART)
    set(SOURCES
        ${SOURCES}
        ${CMAKE_CURRENT_LIST_DIR}/iic_uart.c
        # ========== 新增：MPU6050 和 DFPlayer 驱动文件 ==========
        ${CMAKE_CURRENT_LIST_DIR}/mpu6050.c
        ${CMAKE_CURRENT_LIST_DIR}/dfplayer.c
        # ========================================================
        # 修正路径，指向子文件夹
        ${CMAKE_SOURCE_DIR}/application/samples/products/sle_uart/sle_uart_server/sle_uart_server.c
        ${CMAKE_SOURCE_DIR}/application/samples/products/sle_uart/sle_uart_server/sle_uart_server_adv.c
        PARENT_SCOPE
    )
    set(GLOBAL_INCLUDE
        ${GLOBAL_INCLUDE}
        # 头文件路径同步添加两级目录
        ${CMAKE_SOURCE_DIR}/application/samples/products/sle_uart
        ${CMAKE_SOURCE_DIR}/application/samples/products/sle_uart/sle_uart_server
        PARENT_SCOPE
    )
endif()