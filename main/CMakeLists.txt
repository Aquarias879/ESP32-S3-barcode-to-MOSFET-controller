idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES usb esp_driver_gpio spiffs esp_driver_ledc
                       )
idf_build_set_property(PROJECT_PARTITIONS
                       "${CMAKE_SOURCE_DIR}/partitions.csv"
                       APPEND)
set(SPIFFS_IMAGE_DIR "${CMAKE_SOURCE_DIR}/spiffs")  # source folder
spiffs_create_partition_image(storage                     # CSV label
                              ${SPIFFS_IMAGE_DIR}
                              FLASH_IN_PROJECT)
