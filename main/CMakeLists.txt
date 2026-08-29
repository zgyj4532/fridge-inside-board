set(BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../boards/fridge-inside-board")

idf_component_register(
    SRCS
        "app_main.cpp"
        "board1_agent_client.cpp"
        "board1_network.cpp"
        "${BOARD_DIR}/fridge_inside_board.cc"
        "${BOARD_DIR}/sht30.cc"
        "${BOARD_DIR}/spl07.cc"
        "${BOARD_DIR}/status_lcd.cc"
        "${BOARD_DIR}/status_oled.cc"
    INCLUDE_DIRS
        "."
        "${BOARD_DIR}"
    REQUIRES
        agent_link
        esp_adc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_spi
        esp_event
        esp_http_client
        esp_lcd
        esp_netif
        esp_wifi
        json
        nvs_flash
        vl53l0x
)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-missing-field-initializers)
