idf_component_register(
    SRCS "motor_control.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES driver esp_driver_gptimer
)
