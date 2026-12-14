idf_component_register(
    SRCS main.c capture.c c5ctl.c link.c params.c usb_desc.c
    INCLUDE_DIRS . tusb
    PRIV_REQUIRES espressif__tinyusb esp_driver_parlio esp_driver_gpio esp_driver_uart usb esp_mm esp_timer app_update)

# The packers run on every captured byte (40 MB/s); the IDF default -Og left
# S10 at 100% of a core. Measured 2026-10-24.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)

# TinyUSB reads our tusb_config.h.
idf_component_get_property(tusb_lib espressif__tinyusb COMPONENT_LIB)
target_include_directories(${tusb_lib} PUBLIC "${COMPONENT_DIR}/tusb")
