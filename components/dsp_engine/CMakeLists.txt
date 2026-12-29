idf_component_register(
    SRCS "dsp_engine.c" "analog_device_model.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        nvs_flash
        esp_hw_support
        esp-dsp
        freertos
        log
)

# The sample-rate ECC83 hot path benefits from aggressive local optimization.
# Keep this file isolated so the rest of the DSP/API retains the IDF defaults.
set_source_files_properties(
    analog_device_model.c
    PROPERTIES COMPILE_OPTIONS "-O3"
)
