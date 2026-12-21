# BQ25628E driver component (exactly two source files: bq25628e.c / bq25628e.h).
# "driver" provides driver/i2c_master.h on every ESP-IDF 5.x release
# (on 5.3+ it pulls in esp_driver_i2c).
idf_component_register(SRCS "bq25628e.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_timer)
