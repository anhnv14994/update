idf_component_register(
    SRCS "dsp_engine.c" "analog_device_model.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        nvs_flash
        esp_hw_support
        esp-dsp
)
