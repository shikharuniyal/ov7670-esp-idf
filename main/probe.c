// probe.c - measure the camera's signals without an oscilloscope or multimeter.
//
// Tool: the ESP32's PCNT (pulse counter) peripheral. It counts edges on a pin in
// hardware, up to tens of MHz, so it works as a frequency counter. It can also count
// only while a second "gate" pin is high: counting PCLK only while HREF is high
// gives the number of bytes per line.
#include <string.h>
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"
#include "cam.h"

#define PCNT_LIMIT  30000   // the hardware counter is 16-bit; the driver adds up overflows for us
#define GLITCH_NS   25      // the "filtered" PCLK counter ignores pulses shorter than 25 ns

static pcnt_unit_handle_t pclk_raw;       // counts every PCLK rising edge
static pcnt_unit_handle_t pclk_filtered;  // same, but ignores very short pulses (ringing)
static pcnt_unit_handle_t pclk_in_href;   // counts PCLK edges only while HREF is high = data bytes
static pcnt_unit_handle_t href_count;     // counts HREF rising edges = lines

// Build one counter: count rising edges of edge_pin, optionally only while gate_pin is high.
static pcnt_unit_handle_t make_counter(int edge_pin, int gate_pin, int glitch_ns)
{
    pcnt_unit_config_t unit_cfg = {
        .low_limit  = -PCNT_LIMIT,     // counter range (must include 0)
        .high_limit =  PCNT_LIMIT,
        .flags.accum_count = 1,        // keep the running total past the 16-bit limit
    };
    pcnt_unit_handle_t unit;
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &unit));

    if (glitch_ns > 0) {
        pcnt_glitch_filter_config_t filter = { .max_glitch_ns = glitch_ns }; // shorter pulses are ignored
        ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(unit, &filter));
    }

    pcnt_chan_config_t chan_cfg = {
        .edge_gpio_num  = edge_pin,    // pin whose edges are counted
        .level_gpio_num = gate_pin,    // pin that enables counting, -1 = none
    };
    pcnt_channel_handle_t chan;
    ESP_ERROR_CHECK(pcnt_new_channel(unit, &chan_cfg, &chan));

    // rising edge: +1, falling edge: do nothing
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_HOLD));

    if (gate_pin >= 0) {
        // gate high: count normally; gate low: freeze the counter
        ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_HOLD));
    }

    // the overflow points must be "watch points" for the running total to work
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, PCNT_LIMIT));
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(unit, -PCNT_LIMIT));

    ESP_ERROR_CHECK(pcnt_unit_enable(unit));       // power it up
    ESP_ERROR_CHECK(pcnt_unit_clear_count(unit));  // start from zero
    ESP_ERROR_CHECK(pcnt_unit_start(unit));        // start counting
    return unit;
}

static int read_count(pcnt_unit_handle_t unit)
{
    int count = 0;
    pcnt_unit_get_count(unit, &count);
    return count;
}

void probe_init(void)
{
    pclk_raw      = make_counter(PIN_PCLK, -1, 0);
    pclk_filtered = make_counter(PIN_PCLK, -1, GLITCH_NS);
    pclk_in_href  = make_counter(PIN_PCLK, PIN_HREF, 0);
    href_count    = make_counter(PIN_HREF, -1, 0);
}

void probe_pclk(int window_ms, float *raw_mhz, float *filtered_mhz)
{
    pcnt_unit_clear_count(pclk_raw);
    pcnt_unit_clear_count(pclk_filtered);
    int64_t t0 = esp_timer_get_time();             // microseconds since boot
    vTaskDelay(pdMS_TO_TICKS(window_ms));          // let the counters run
    int raw = read_count(pclk_raw);
    int filt = read_count(pclk_filtered);
    int64_t t1 = esp_timer_get_time();
    float us = (float)(t1 - t0);
    *raw_mhz      = raw / us;                      // edges per microsecond = MHz
    *filtered_mhz = filt / us;
}

// Busy-wait for a VSYNC rising edge (start of the pulse between frames).
static bool wait_vsync_rise(int64_t deadline_us)
{
    while (gpio_get_level(PIN_VSYNC) == 1) {       // if already high, wait for it to drop first
        if (esp_timer_get_time() > deadline_us) return false;
    }
    while (gpio_get_level(PIN_VSYNC) == 0) {       // now wait for it to go high
        if (esp_timer_get_time() > deadline_us) return false;
    }
    return true;
}

frame_timing_t probe_frame_timing(int frames)
{
    frame_timing_t result = { 0 };
    int64_t deadline = esp_timer_get_time() + 3000000;    // give up after 3 s

    if (!wait_vsync_rise(deadline)) return result;        // we are now between two frames
    pcnt_unit_clear_count(pclk_in_href);
    pcnt_unit_clear_count(href_count);
    int64_t t0 = esp_timer_get_time();

    for (int i = 0; i < frames; i++) {
        if (!wait_vsync_rise(deadline)) return result;    // one more complete frame went by
    }
    int64_t t1 = esp_timer_get_time();
    int lines = read_count(href_count);
    int bytes = read_count(pclk_in_href);

    result.ok              = true;
    result.fps             = frames * 1e6f / (float)(t1 - t0);
    result.lines_per_frame = lines / (float)frames;
    result.bytes_per_line  = lines ? bytes / (float)lines : 0;
    return result;
}

void probe_pin_census(pin_census_t *out, int samples)
{
    const int pins[11] = { PIN_D0, PIN_D1, PIN_D2, PIN_D3, PIN_D4, PIN_D5, PIN_D6, PIN_D7,
                           PIN_PCLK, PIN_HREF, PIN_VSYNC };
    int ones[11] = { 0 };
    int equal[8][8] = { 0 };

    for (int s = 0; s < samples; s++) {
        int bit[11];
        for (int p = 0; p < 11; p++) {
            bit[p] = gpio_get_level(pins[p]);     // 0 or 1
            ones[p] += bit[p];
        }
        for (int i = 0; i < 8; i++)               // compare every pair of data bits
            for (int j = i + 1; j < 8; j++)
                if (bit[i] == bit[j]) equal[i][j]++;
        esp_rom_delay_us(10);                     // spread samples over ~2 frames
    }

    memset(out, 0, sizeof(*out));
    for (int p = 0; p < 11; p++) out->pct_high[p] = 100.0f * ones[p] / samples;
    for (int i = 0; i < 8; i++)
        for (int j = i + 1; j < 8; j++)
            out->same[i][j] = (equal[i][j] == samples);
}
