idf_component_register(
    SRCS
        "fpga_spi_live/signalbench_fpga_spi_live.c"
        "fpga_spi_live/signalbench_fpga_spi_frame.c"
        "fpga_spi_live/signalbench_fpga_link.c"
        "fpga_spi_live/signalbench_link_records.c"
        "fpga_spi_live/signalbench_fpga_ctl.c"
        "fpga_spi_live/signalbench_v5_engine.c"
        "signalbench_stream_frame.c"
        "signalbench_stream_uart.c"
        "signalbench_stream_can.c"
        "signalbench_stream_dio.c"
        "signalbench_stream_spi.c"
        "signalbench_stream_i2c.c"
        "signalbench_stream_manager.c"
        "signalbench_ble_control.c"
        "signalbench_ble_control_proto.c"
        "signalbench_display.c"
        "signalbench_display_view.c"
        "signalbench_display_assets.c"
        "main.c"
    INCLUDE_DIRS "." "fpga_spi_live"
    PRIV_REQUIRES bt nvs_flash esp_driver_gpio esp_driver_spi esp_lcd hal signalbench_board
)
