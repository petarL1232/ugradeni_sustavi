idf_component_register(
    SRCS "ssd1306.c" "ssd1306_i2c_legacy.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver
)