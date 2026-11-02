idf_component_register(
    SRCS
        "fpga_spi_live/signalbench_fpga_spi_live.c"
        "fpga_spi_live/signalbench_fpga_spi_control.c"
        "fpga_spi_live/signalbench_fpga_cfg.c"
        "fpga_spi_live/signalbench_fpga_link.c"
        "fpga_spi_live/signalbench_link_records.c"
        "fpga_spi_live/signalbench_seg_encoder.c"
        "fpga_spi_live/signalbench_rec_pipeline.c"
        "signalbench_stream_spi.c"
        "signalbench_stream_manager.c"
        "signalbench_ble_control.c"
        "signalbench_ble_control_proto.c"
        "main.c"
    INCLUDE_DIRS "." "fpga_spi_live"
    PRIV_REQUIRES bt nvs_flash esp_driver_gpio esp_driver_spi hal signalbench_board
)
