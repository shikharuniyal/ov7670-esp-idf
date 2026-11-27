// sccb.c - read and write the OV7670's registers over SCCB (OmniVision's flavour of I2C).
//
// Two SCCB facts that matter:
//  1. The camera only answers while XCLK is running.
//  2. A read is "write register address, STOP" then a SEPARATE "read 1 byte".
//     The usual I2C repeated-start read fails on many OV7670 modules.
#include <stdio.h>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"
#include "cam.h"

#define SCCB_TIMEOUT_MS  50          // give up on one transfer after 50 ms

static i2c_master_bus_handle_t bus;  // handle = the driver's object for the I2C bus
static i2c_master_dev_handle_t cam;  // handle for the camera on that bus

bool sccb_init(int bus_hz)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = I2C_NUM_0,          // ESP32 has 2 I2C controllers; use #0
        .sda_io_num        = PIN_SIOD,           // data line
        .scl_io_num        = PIN_SIOC,           // clock line
        .clk_source        = I2C_CLK_SRC_DEFAULT,// default clock source for the controller
        .glitch_ignore_cnt = 7,                  // ignore spikes shorter than 7 controller clocks
        .flags.enable_internal_pullup = 1,       // weak (~45k) helper only; the external 4.7k does the real work
    };
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) return false;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,   // classic 7-bit addressing
        .device_address  = OV7670_ADDR,          // 0x21
        .scl_speed_hz    = bus_hz,               // 100 kHz: reliable with long jumpers
    };
    return i2c_master_bus_add_device(bus, &dev_cfg, &cam) == ESP_OK;
}

int sccb_scan(uint8_t *found, int max)
{
    int n = 0;
    for (int addr = 0x08; addr <= 0x77; addr++) {           // all normal 7-bit addresses
        esp_err_t r = i2c_master_probe(bus, addr, SCCB_TIMEOUT_MS);
        if (r == ESP_OK && n < max) {
            found[n++] = (uint8_t)addr;                      // someone acknowledged this address
        } else if (r == ESP_ERR_TIMEOUT) {
            return -1;                                       // bus stuck: a line is held low
        }                                                    // (anything else = nobody at this address)
    }
    return n;
}

bool sccb_write(uint8_t reg, uint8_t val)
{
    uint8_t msg[2] = { reg, val };                           // [register address][value]
    return i2c_master_transmit(cam, msg, 2, SCCB_TIMEOUT_MS) == ESP_OK;
}

bool sccb_read(uint8_t reg, uint8_t *val)
{
    // phase 1: tell the camera which register (ends with STOP)
    if (i2c_master_transmit(cam, &reg, 1, SCCB_TIMEOUT_MS) != ESP_OK) return false;
    // phase 2: a separate transfer that reads one byte back
    return i2c_master_receive(cam, val, 1, SCCB_TIMEOUT_MS) == ESP_OK;
}

int sccb_write_table(const reg_val_t *t)
{
    int failed = 0;
    for (int i = 0; t[i].reg != TABLE_END; i++) {
        if (!sccb_write(t[i].reg, t[i].val)) {
            printf("    write FAILED: reg 0x%02X <- 0x%02X\n", t[i].reg, t[i].val);
            failed++;
        }
        vTaskDelay(1);                                       // 1 ms breathing room between writes
    }
    return failed;
}

int sccb_verify_table(const reg_val_t *t)
{
    int mismatches = 0;
    for (int i = 0; t[i].reg != TABLE_END; i++) {
        uint8_t got = 0;
        bool ok = sccb_read(t[i].reg, &got);
        if (!ok || got != t[i].val) {
            printf("    verify: reg 0x%02X wrote 0x%02X read %s0x%02X\n",
                   t[i].reg, t[i].val, ok ? "" : "(read failed) ", got);
            mismatches++;
        }
    }
    return mismatches;
}
