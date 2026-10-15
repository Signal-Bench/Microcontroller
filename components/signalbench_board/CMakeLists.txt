# SignalBench board support (Charles): power button, charger status, LEDs, BQ27411 gauge.
idf_component_register(
    SRCS
        "src/sbb_main.c"
        "src/sbb_i2c.c"
        "src/sbb_exp.c"
        "src/sbb_gauge.c"
        "src/sbb_dm.c"
        "src/sbb_policy.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES esp_driver_gpio esp_timer esp_rom log
)

# Strict warnings for this component only (does not affect the rest of the project).
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow -Wformat=2)
