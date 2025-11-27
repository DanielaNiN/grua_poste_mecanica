idf_component_register(SRCS "blink_example_main.c"
                        REQUIRES driver log motor_control esp_adc
                       INCLUDE_DIRS ".")
