# Which .c files make up the program, and which ESP-IDF components they use.
# (Component names below need ESP-IDF v5.3 or newer; build tested on v6.1.1.)
idf_component_register(
    SRCS
        "main.c"      # the 5-step debug sequence + live streaming
        "xclk.c"      # 8 MHz master clock for the camera (LEDC peripheral)
        "sccb.c"      # read/write camera registers (I2C peripheral)
        "probe.c"     # "poor man's oscilloscope" (PCNT pulse counters)
        "capture.c"   # frame grabber (I2S0 camera mode + DMA)
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_ledc   # ledc_timer_config(), ledc_channel_config()
        esp_driver_i2c    # i2c_new_master_bus(), i2c_master_transmit()
        esp_driver_pcnt   # pcnt_new_unit(), pcnt_unit_get_count()
        esp_driver_gpio   # gpio_config(), gpio_get_level()
        esp_driver_uart   # uart_write_bytes() for the binary image stream
        esp_timer         # esp_timer_get_time(): microsecond clock
        esp_hw_support    # periph_module_enable(), heap_caps DMA flags
        esp_rom           # esp_rom_gpio_connect_in_signal(), lldesc_t
        soc               # I2S0 register struct, GPIO signal numbers
        heap              # heap_caps_malloc()
)
