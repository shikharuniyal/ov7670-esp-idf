// capture.c - the frame grabber: ESP32's built-in "soft-DCMI".
//
// The STM32 plan was: timer counts PCLK edges -> each edge triggers DMA -> DMA copies
// the GPIO input register to RAM; EXTI on HREF/VSYNC starts and stops it.
// The ESP32 has all of that in one block: I2S0 has a hidden CAMERA MODE.
//   * PCLK  -> I2S0 "WS" input      : each rising edge latches the 8 data pins
//   * HREF  -> I2S0 "H_ENABLE" input: bytes are only kept while HREF is high (hardware gating,
//                                     replaces the EXTI-on-HREF start/stop)
//   * D0-D7 -> I2S0 data inputs      : through the GPIO matrix, so ANY pins work
//   * I2S0's DMA engine follows a linked list of descriptors and fills our RAM buffer
//   * VSYNC : we start the DMA during the gap between frames (replaces EXTI on VSYNC)
//
// The public ESP-IDF I2S driver only does audio, so camera mode is set up directly
// through the I2S0 registers (struct I2S0 from soc/i2s_struct.h). esp32-camera does the same.
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_rom_gpio.h"             // esp_rom_gpio_connect_in_signal(): GPIO matrix routing
#include "soc/gpio_sig_map.h"         // I2S0I_..._IDX: ID numbers of peripheral input signals
#include "soc/i2s_struct.h"           // I2S0: the I2S0 registers as a C struct
#include "esp_private/periph_ctrl.h"  // periph_module_enable(): clock on + reset released
#include "esp32/rom/lldesc.h"         // lldesc_t: the DMA descriptor format
#include "pins.h"
#include "cam.h"

// ---------- DMA memory layout ----------
// ESP32 quirk: in this mode each camera byte is stored as a 16-bit slot, so one
// 32-bit word holds 2 camera bytes:   [ 0x00 | byte A | 0x00 | byte B ]   (A came first)
// One pixel = 2 camera bytes = exactly one 32-bit word.
#define DMA_BYTES_PER_FRAME  (CAM_BYTES_PER_FRAME * 2)      // 76,800 bytes
#define DMA_WORDS_PER_FRAME  (DMA_BYTES_PER_FRAME / 4)      // 19,200 words = 19,200 pixels
#define DMA_BYTES_PER_LINE   (CAM_BYTES_PER_LINE * 2)       // 640 bytes
#define LINES_PER_DESC       6                              // one descriptor holds 6 lines
#define DESC_BYTES           (DMA_BYTES_PER_LINE * LINES_PER_DESC) // 3,840 (hardware max 4,095)
#define DESC_COUNT           (FRAME_H / LINES_PER_DESC)     // 20 descriptors per frame
#define FILL_BYTE            0xAA   // pre-fill; DMA writes 0x00 in padding, so we can see how far it got

#ifndef GPIO_MATRIX_CONST_ONE_INPUT
#define GPIO_MATRIX_CONST_ONE_INPUT  0x38   // GPIO-matrix code for "constant logic 1" (older IDF versions)
#endif

static DMA_ATTR lldesc_t desc[DESC_COUNT]; // descriptor list, in RAM the DMA can read (DMA_ATTR)
static uint8_t *dma_buf = NULL;            // where the DMA writes the frame

static void input_pin(int pin)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,       // which pin (bit mask, one bit per GPIO)
        .mode         = GPIO_MODE_INPUT,   // listen only
        .pull_up_en   = GPIO_PULLUP_DISABLE,   // the camera drives these lines itself
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE, // no interrupt
    };
    gpio_config(&cfg);
}

// Pulse every reset bit of the receiver and its DMA (write 1 then 0).
static void i2s_reset_receiver(void)
{
    I2S0.conf.rx_reset = 1;         I2S0.conf.rx_reset = 0;          // receiver logic
    I2S0.conf.rx_fifo_reset = 1;    I2S0.conf.rx_fifo_reset = 0;     // receive FIFO
    I2S0.lc_conf.in_rst = 1;        I2S0.lc_conf.in_rst = 0;         // DMA input channel
    I2S0.lc_conf.ahbm_fifo_rst = 1; I2S0.lc_conf.ahbm_fifo_rst = 0;  // DMA bus FIFO
    I2S0.lc_conf.ahbm_rst = 1;      I2S0.lc_conf.ahbm_rst = 0;       // DMA bus interface
}

bool capture_init(void)
{
    // 1) A buffer the DMA engine may write to (internal RAM, word aligned)
    dma_buf = heap_caps_malloc(DMA_BYTES_PER_FRAME, MALLOC_CAP_DMA);
    if (dma_buf == NULL) return false;

    // 2) Descriptor chain: "write up to 3,840 bytes here, then continue at the next one"
    for (int i = 0; i < DESC_COUNT; i++) {
        desc[i].size   = DESC_BYTES;                  // capacity of this chunk
        desc[i].length = 0;                           // bytes actually written (hardware fills it in)
        desc[i].offset = 0;                           // unused here
        desc[i].sosf   = 0;                           // unused here
        desc[i].eof    = 0;                           // "end of frame" marker, set by hardware
        desc[i].owner  = 1;                           // 1 = DMA may write it, 0 = belongs to the CPU
        desc[i].buf    = dma_buf + i * DESC_BYTES;    // where this chunk lands
        desc[i].empty  = (i + 1 < DESC_COUNT) ? (uint32_t)&desc[i + 1] : 0;  // next link (0 = end)
    }

    // 3) Wire the pins to I2S0's inputs through the GPIO matrix (a software-controlled switchboard)
    const int data_pins[8] = { PIN_D0, PIN_D1, PIN_D2, PIN_D3, PIN_D4, PIN_D5, PIN_D6, PIN_D7 };
    const int data_sigs[8] = { I2S0I_DATA_IN0_IDX, I2S0I_DATA_IN1_IDX, I2S0I_DATA_IN2_IDX,
                               I2S0I_DATA_IN3_IDX, I2S0I_DATA_IN4_IDX, I2S0I_DATA_IN5_IDX,
                               I2S0I_DATA_IN6_IDX, I2S0I_DATA_IN7_IDX };
    for (int i = 0; i < 8; i++) {
        input_pin(data_pins[i]);
        esp_rom_gpio_connect_in_signal(data_pins[i], data_sigs[i], false);  // false = not inverted
    }
    input_pin(PIN_PCLK);
    input_pin(PIN_HREF);
    input_pin(PIN_VSYNC);
    esp_rom_gpio_connect_in_signal(PIN_PCLK, I2S0I_WS_IN_IDX, false);      // PCLK = sampling clock
    esp_rom_gpio_connect_in_signal(PIN_HREF, I2S0I_H_ENABLE_IDX, false);   // HREF = "byte is valid"
    // I2S0 keeps a byte only when V_SYNC, H_SYNC and H_ENABLE are all 1. We tie the first
    // two to a constant 1 and handle frame start ourselves (start DMA between frames).
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2S0I_V_SYNC_IDX, false);
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT, I2S0I_H_SYNC_IDX, false);

    // 4) Turn I2S0 into a parallel camera receiver
    periph_module_enable(PERIPH_I2S0_MODULE);  // give the block a clock, release its reset
    I2S0.clkm_conf.clk_en = 1;                 // enable the block's internal clock gate
    i2s_reset_receiver();

    I2S0.conf.rx_slave_mod   = 1;   // slave: the camera's PCLK clocks us
    I2S0.conf.rx_right_first = 0;   // audio channel order: irrelevant in camera mode
    I2S0.conf.rx_msb_right   = 0;   // audio bit order: irrelevant in camera mode
    I2S0.conf.rx_msb_shift   = 0;   // no 1-bit delay (an audio framing feature)
    I2S0.conf.rx_mono        = 0;   // not mono audio
    I2S0.conf.rx_short_sync  = 0;   // not short-frame audio sync

    I2S0.conf2.lcd_en    = 1;       // parallel mode (called "LCD mode") instead of serial audio
    I2S0.conf2.camera_en = 1;       // receive direction of parallel mode = camera mode

    I2S0.clkm_conf.clka_en      = 0;  // clock source: 160 MHz PLL (not the audio PLL)
    I2S0.clkm_conf.clkm_div_num = 2;  // 160 / 2 = 80 MHz internal clock, far above PCLK
    I2S0.clkm_conf.clkm_div_a   = 0;  // no fractional divider part
    I2S0.clkm_conf.clkm_div_b   = 0;

    I2S0.fifo_conf.dscr_en              = 1;  // move FIFO data with descriptor-based DMA
    I2S0.fifo_conf.rx_fifo_mod          = 1;  // sampling mode: 2 camera bytes per 32-bit word
    I2S0.fifo_conf.rx_fifo_mod_force_en = 1;  // apply the mode above
    I2S0.conf_chan.rx_chan_mod          = 1;  // channel mode used for camera capture (reference value)
    I2S0.sample_rate_conf.rx_bits_mod   = 0;  // bit width setting: 0 in camera mode
    I2S0.timing.val         = 0;              // no extra delays on the inputs
    I2S0.timing.rx_dsync_sw = 1;              // re-synchronise inputs to the internal clock (reference value)
    return true;
}

static bool wait_level(int pin, int level, int64_t deadline_us)
{
    while (gpio_get_level(pin) != level) {
        if (esp_timer_get_time() > deadline_us) return false;
    }
    return true;
}

int capture_frame(uint8_t *out, int timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;

    // 1) Re-arm: pre-fill the buffer and hand every descriptor back to the DMA
    memset(dma_buf, FILL_BYTE, DMA_BYTES_PER_FRAME);
    for (int i = 0; i < DESC_COUNT; i++) {
        desc[i].length = 0;
        desc[i].eof    = 0;
        desc[i].owner  = 1;
    }

    // 2) Stop, reset, and point the DMA at the first descriptor
    I2S0.conf.rx_start = 0;
    I2S0.in_link.stop  = 1;
    i2s_reset_receiver();
    I2S0.rx_eof_num   = DMA_WORDS_PER_FRAME;                 // raise "done" after this many words
    I2S0.in_link.addr = ((uint32_t)&desc[0]) & 0xFFFFF;      // register holds the low 20 address bits
    I2S0.int_clr.val  = 0xFFFFFFFF;                          // clear all old event flags

    // 3) Wait for the gap between frames: VSYNC pulse starts, then ends.
    //    After it ends there are ~17 empty lines before line 1, plenty of time to start.
    if (!wait_level(PIN_VSYNC, 1, deadline)) return -1;
    if (!wait_level(PIN_VSYNC, 0, deadline)) return -1;

    // 4) Go: start the DMA channel, then the receiver
    I2S0.in_link.start = 1;
    I2S0.conf.rx_start = 1;

    // 5) Wait until the LAST word of the buffer has been written (its padding turns 0x00),
    //    or time runs out. The DMA writes in order, so this means the whole frame is in.
    //    (Internal RAM has no cache on the ESP32, so the CPU sees DMA writes directly.)
    volatile uint32_t *last_word = (volatile uint32_t *)(dma_buf + DMA_BYTES_PER_FRAME - 4);
    while ((*last_word & 0xFF00FF00) != 0) {
        if (esp_timer_get_time() > deadline) break;
    }
    I2S0.conf.rx_start = 0;
    I2S0.in_link.stop  = 1;

    // 6) Unpack [00 A 00 B] words into the plain camera byte stream A B A B ...
    const uint32_t *word = (const uint32_t *)dma_buf;
    int pixels = 0;
    for (int i = 0; i < DMA_WORDS_PER_FRAME; i++) {
        if ((word[i] & 0xFF00FF00) != 0) break;   // padding not zero -> DMA never wrote here
        out[2 * i]     = (word[i] >> 16) & 0xFF;  // byte A (sent first by the camera)
        out[2 * i + 1] =  word[i]        & 0xFF;  // byte B
        pixels++;
    }
    return pixels;
}

void capture_debug_dump(void)
{
    const uint32_t *word = (const uint32_t *)dma_buf;
    printf("    first DMA words: %08lX %08lX %08lX %08lX  (expected pattern 00xx00xx; AAAAAAAA = never written)\n",
           (unsigned long)word[0], (unsigned long)word[1], (unsigned long)word[2], (unsigned long)word[3]);
    printf("    I2S0 raw event flags: 0x%08lX  (in_suc_eof = %d: 1 means the full word count arrived)\n",
           (unsigned long)I2S0.int_raw.val, (int)I2S0.int_raw.in_suc_eof);
}
