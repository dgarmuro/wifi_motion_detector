idf_component_register(SRCS "queue_functions.c" "previo.c" "motion_detector.c"
                    PRIV_REQUIRES esp_wifi nvs_flash
                    INCLUDE_DIRS ".")
