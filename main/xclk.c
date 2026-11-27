// xclk.c - generate the camera's master clock (XCLK) with the LEDC peripheral.
//
// Why: the OV7670 has no oscillator of its own. Everything inside it, including the
// register interface, runs from this clock. No XCLK = no picture AND no register access.
//
// LEDC is the ESP32's PWM block (named after LED dimming). We use its smallest
// resolution (1 bit) so it can run fast: output = 80 MHz / (divider x 2) = 8 MHz.
#include "driver/ledc.h"
#include "esp_err.h"
#include "pins.h"
#include "cam.h"

void xclk_start(int freq_hz)
{
    ledc_timer_config_t timer = {
        .speed_mode      = LEDC_HIGH_SPEED_MODE, // ESP32's LEDC group that updates in hardware
        .timer_num       = LEDC_TIMER_0,         // one of 4 internal counters
        .duty_resolution = LEDC_TIMER_1_BIT,     // counter counts 0,1,0,1: only 50% duty, but max speed
        .freq_hz         = freq_hz,              // 8,000,000 = 8 MHz
        .clk_cfg         = LEDC_USE_APB_CLK,     // count the 80 MHz APB bus clock
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));  // ESP_ERROR_CHECK = stop with a message if it fails

    ledc_channel_config_t channel = {
        .gpio_num   = PIN_XCLK,                  // output pin
        .speed_mode = LEDC_HIGH_SPEED_MODE,      // must match the timer above
        .channel    = LEDC_CHANNEL_0,            // one of 8 output channels
        .timer_sel  = LEDC_TIMER_0,              // which counter drives this channel
        .duty       = 1,                         // high for 1 of 2 counts = 50% square wave
        .hpoint     = 0,                         // go high at count 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}
