// main.c - OV7670 bring-up in 5 checked steps, then live streaming to viewer.py.
//
// Each step proves one layer works before the next one depends on it:
//   1. power + XCLK + all 11 camera output wires     (no registers needed)
//   2. the SCCB register bus                          (read ID, write + see the effect)
//   3. QQVGA register tables                          (120 lines x 320 bytes measured)
//   4. I2S + DMA capture                              (test pattern, real image, light test)
//   5. live stream over USB serial
// Open a serial monitor at 921600 baud (or run viewer.py) and read the report.
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "pins.h"
#include "cam.h"
#include "ov7670_regs.h"

// ===================== SETTINGS YOU MAY CHANGE =====================
#define RUN_UP_TO_STEP  5  //2       // run steps 1..N, then stop. 5 = live stream to viewer.py
#define USE_GRAYSCALE   1         // 1 = grayscale (19.2 KB per frame), 0 = RGB565 colour (38.4 KB)
#define XCLK_HZ         8000000   // camera master clock: 8 MHz
#define SCCB_HZ         100000    // register bus speed: 100 kHz
#define Y_BYTE          0         // where Y sits in each 2-byte YUV pair: 0 = "Y U Y V" order
#define STOP_ON_FAIL    1 // 0          // 1 = stop at the first step that fails
#define SERIAL_BAUD     921600    // USB serial speed; must match viewer.py / the serial monitor

// ===================== expected numbers (worked out from the datasheet) =====================
// Before any register write the OV7670 runs VGA YUV with PCLK = XCLK.
// One VGA frame = 510 lines x 1568 PCLK periods (784 pixel times x 2 bytes per pixel).
#define VGA_PCLKS_PER_FRAME  (510.0f * 1568.0f)
#define DEFAULT_PCLK_MHZ     (XCLK_HZ / 1e6f)                       // 8.00 MHz
#define DEFAULT_FPS          (XCLK_HZ / VGA_PCLKS_PER_FRAME)        // 10.0 frames/s
// After our QQVGA table: internal clock = XCLK / 2, and PCLK = internal clock / 4.
#define QQVGA_INTERNAL_HZ    (XCLK_HZ / 1.0f)                       // 4 MHz
#define QQVGA_PCLK_MHZ       (QQVGA_INTERNAL_HZ / 4.0f / 1e6f)      // 1.00 MHz
#define QQVGA_FPS            (QQVGA_INTERNAL_HZ / VGA_PCLKS_PER_FRAME) // 5.0 frames/s

#define FRAME_PIXELS  (FRAME_W * FRAME_H)  // 19,200
#define FMT_GRAY      1                    // packet format codes understood by viewer.py
#define FMT_RGB565    2

static uint8_t *frame = NULL;   // one frame exactly as the camera sent it (38,400 bytes)
static int failures = 0;        // [FAIL] lines in the current step
static int warnings = 0;        // [WARN] lines in the current step

// ===================== small helpers =====================
static void fail(const char *hint) { printf("  [FAIL] %s\n", hint); failures++; }
static void warn(const char *hint) { printf("  [WARN] %s\n", hint); warnings++; }

static bool near(float value, float target, float tolerance_pct)
{
    return fabsf(value - target) <= fabsf(target) * tolerance_pct / 100.0f;
}

static void step_title(int n, const char *what)
{
    failures = 0;
    warnings = 0;
    printf("\n================ STEP %d: %s ================\n", n, what);
}

static void stop_here(const char *why)
{
    printf("\n==== %s ====\n", why);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));   // park here forever
}

// Print the step result, and stop if it failed or if this was the last step requested.
static void end_step(int n)
{
    if (failures == 0) printf("\n  STEP %d RESULT: PASS (%d warning(s))\n", n, warnings);
    else               printf("\n  STEP %d RESULT: FAIL (%d problem(s) listed above)\n", n, failures);

    if (failures > 0 && STOP_ON_FAIL)
        stop_here("Stopped. Fix the [FAIL] lines above, then press the board's reset (EN) button");
    if (n >= RUN_UP_TO_STEP)
        stop_here("Done. Raise RUN_UP_TO_STEP in main.c to run the next step");
}

// Brightness 0..255 of one pixel, for either output format.
static int luma(const uint8_t *raw, int pixel)
{
#if USE_GRAYSCALE
    return raw[2 * pixel + Y_BYTE];                       // the Y byte IS brightness
#else
    int v = (raw[2 * pixel] << 8) | raw[2 * pixel + 1];   // RGB565, high byte first
    int r = ((v >> 11) & 0x1F) * 255 / 31;                // 5 bits red   -> 0..255
    int g = ((v >> 5)  & 0x3F) * 255 / 63;                // 6 bits green -> 0..255
    int b = ( v        & 0x1F) * 255 / 31;                // 5 bits blue  -> 0..255
    return (77 * r + 150 * g + 29 * b) >> 8;              // standard luma weights (sum = 256)
#endif
}

static float mean_luma(const uint8_t *raw)
{
    long sum = 0;
    for (int i = 0; i < FRAME_PIXELS; i++) sum += luma(raw, i);
    return sum / (float)FRAME_PIXELS;
}

// Draw the frame in the serial monitor: 80 x 30 characters, dark -> bright.
static void ascii_art(const uint8_t *raw)
{
    const char *ramp = " .:-=+*#%@";
    char line[FRAME_W / 2 + 1];
    for (int row = 0; row < FRAME_H; row += 4) {          // every 4th row (characters are tall)
        for (int col = 0; col < FRAME_W; col += 2) {      // every 2nd column
            line[col / 2] = ramp[luma(raw, row * FRAME_W + col) * 10 / 256];
        }
        line[FRAME_W / 2] = '\0';
        printf("  |%s|\n", line);
    }
}

// Mean and spread (standard deviation) of every other byte, starting at `first`.
static void byte_stats(const uint8_t *raw, int first, float *mean, float *spread)
{
    double sum = 0, sum_sq = 0;
    int n = 0;
    for (int i = first; i < CAM_BYTES_PER_FRAME; i += 2) {
        sum += raw[i];
        sum_sq += raw[i] * raw[i];
        n++;
    }
    *mean = sum / n;
    *spread = sqrt(sum_sq / n - (*mean) * (*mean));
}

// Send one frame as a binary packet: magic(4) width(2) height(2) format(1) pixels checksum(2)
static void send_frame(const uint8_t *data, int w, int h, int format)
{
    int n = w * h * (format == FMT_GRAY ? 1 : 2);
    uint16_t sum = 0;
    for (int i = 0; i < n; i++) sum += data[i];           // simple 16-bit checksum

    uint8_t header[9] = { 0xAA, 0x55, 0xAA, 0x55,         // magic: never appears in text logs
                          w & 0xFF, w >> 8, h & 0xFF, h >> 8, (uint8_t)format };
    uint8_t tail[2] = { sum & 0xFF, sum >> 8 };

    fflush(stdout);                                       // finish any pending text first
    uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(100));
    uart_write_bytes(UART_NUM_0, header, sizeof header);
    uart_write_bytes(UART_NUM_0, data, n);
    uart_write_bytes(UART_NUM_0, tail, sizeof tail);
    uart_wait_tx_done(UART_NUM_0, portMAX_DELAY);         // fully sent before any new text
}

// ===================== STEP 1 =====================
static void step1_clock_and_wires(void)
{
    step_title(1, "XCLK on, then listen to the camera (no registers yet)");

    xclk_start(XCLK_HZ);
    printf("  XCLK: %.1f MHz square wave on GPIO%d\n", XCLK_HZ / 1e6, PIN_XCLK);
    vTaskDelay(pdMS_TO_TICKS(300));                       // give the sensor a moment to wake up

    // --- 1a: is there a pixel clock, and is it clean? ---
    float raw, filtered;
    probe_pclk(100, &raw, &filtered);
    printf("  PCLK      : %.3f MHz   (expect ~%.2f, equal to XCLK)\n", raw, DEFAULT_PCLK_MHZ);
    if (raw < 0.05f) {
        fail("No pixel clock. Check: camera 3V3 and GND; XCLK wire on GPIO4; PWDN to GND; "
             "RESET to 3V3; PCLK wire on GPIO19.");
        return;
    }
    if (!near(raw, DEFAULT_PCLK_MHZ, 10))
        warn("PCLK should equal XCLK now. Much higher = extra edges (ringing) on PCLK; "
             "lower or unstable = XCLK reaches the camera badly.");

    float extra_pct = (raw - filtered) / filtered * 100.0f;
    printf("  Ringing   : raw %.3f vs glitch-filtered %.3f MHz -> %.1f%% extra edges (expect ~0)\n",
           raw, filtered, extra_pct);
    if (extra_pct > 2.0f)
        warn("Short extra pulses on PCLK. Shorten PCLK/XCLK wires, keep them apart, "
             "twist PCLK with GND, or add a 33-100 Ohm resistor in series at the camera.");

    // --- 1b: does every wire carry a live signal? ---
    pin_census_t c;
    probe_pin_census(&c, 20000);
    const char *names[11] = { "D0", "D1", "D2", "D3", "D4", "D5", "D6", "D7", "PCLK", "HREF", "VSYNC" };
    const int gpios[11] = { PIN_D0, PIN_D1, PIN_D2, PIN_D3, PIN_D4, PIN_D5, PIN_D6, PIN_D7,
                            PIN_PCLK, PIN_HREF, PIN_VSYNC };
    printf("  Pin activity (%% of 20,000 random samples that read 1):\n");
    for (int p = 0; p < 11; p++) {
        printf("    %-5s GPIO%-2d %6.1f%%", names[p], gpios[p], c.pct_high[p]);
        if (p == 8)  printf("   (expect ~50: square wave)");
        if (p == 9)  printf("   (expect ~75: high during most of each line)");
        if (p == 10) printf("   (expect ~0.6: short pulse once per frame)");
        printf("\n");
        if (c.pct_high[p] == 0.0f || c.pct_high[p] == 100.0f) {
            char msg[160];
            if (p >= 8) {          // timing signals must always move
                snprintf(msg, sizeof msg, "%s (GPIO%d) never changes: loose wire or wrong pin.",
                         names[p], gpios[p]);
                fail(msg);
            } else {               // a data bit can sit still in a pitch-dark scene; step 4 decides
                snprintf(msg, sizeof msg, "%s (GPIO%d) never changed: loose wire, OR the scene is pitch dark "
                         "(point the camera at a lit area and reset). Step 4 re-checks this.", names[p], gpios[p]);
                warn(msg);
            }
        }
    }
    for (int i = 0; i < 8; i++)
        for (int j = i + 1; j < 8; j++)
            if (c.same[i][j] && c.pct_high[i] > 0 && c.pct_high[i] < 100) {
                char msg[160];
                snprintf(msg, sizeof msg, "D%d and D%d were ALWAYS equal: wires touching, "
                         "or both on the same camera pin. Step 4 re-checks this.", i, j);
                warn(msg);
            }

    // --- 1c: frame structure ---
    frame_timing_t t = probe_frame_timing(3);
    if (!t.ok) {
        fail("No VSYNC pulses within 3 s: check the VSYNC wire (GPIO27).");
        return;
    }
    printf("  Frames    : %.1f per second   (expect ~%.1f)\n", t.fps, DEFAULT_FPS);
    printf("  Lines     : %.1f per frame    (expect 480: default VGA)\n", t.lines_per_frame);
    printf("  Bytes     : %.1f per line     (expect 1280 = 640 pixels x 2 bytes)\n", t.bytes_per_line);
    if (!near(t.lines_per_frame, 480, 1))
        warn("Line count is off: check the HREF wire (GPIO23); ringing on HREF adds false lines.");
    if (!near(t.bytes_per_line, 1280, 1))
        warn("Bytes per line is off: extra or missing PCLK edges (ringing / loose PCLK wire).");
}

// ===================== STEP 2 =====================
static void step2_registers(void)
{
    step_title(2, "Talk to the camera's registers over SCCB (I2C)");
    printf("  bus: SDA=GPIO%d  SCL=GPIO%d  at %d kHz\n", PIN_SIOD, PIN_SIOC, SCCB_HZ / 1000);

    if (!sccb_init(SCCB_HZ)) {
        fail("Could not start the I2C driver (pin conflict?).");
        return;
    }

    // --- 2a: who is on the bus? ---
    uint8_t found[16];
    int n = sccb_scan(found, 16);
    if (n < 0) {
        fail("The I2C bus is stuck (timeout): SIOC or SIOD is held low. Check for a short to GND, "
             "swapped wires, or a pull-up going to GND instead of 3.3V.");
        return;
    }
    bool camera_found = false;
    printf("  scan: %d device(s) answered:", n);
    for (int i = 0; i < n; i++) {
        printf(" 0x%02X", found[i]);
        if (found[i] == OV7670_ADDR) camera_found = true;
    }
    printf("   (expect 0x21)\n");
    if (!camera_found) {
        if (n == 0)
            fail("Nobody answered. 1) XCLK must be running (step 1 passed?) "
                 "2) 4.7k pull-ups from SIOC and SIOD to 3.3V "
                 "3) SIOD on GPIO18, SIOC on GPIO13, not swapped "
                 "4) try SCCB_HZ 50000.");
        else
            fail("Something answered, but not at 0x21. Is this an OV7670?");
        return;
    }

    // --- 2b: read the identity registers ---
    const uint8_t id_reg[4]    = { REG_PID, REG_VER, REG_MIDH, REG_MIDL };
    const uint8_t id_expect[4] = { 0x76,    0x73,    0x7F,     0xA2 };
    const char   *id_name[4]   = { "PID",   "VER",   "MIDH",   "MIDL" };
    for (int i = 0; i < 4; i++) {
        uint8_t v = 0;
        bool ok = sccb_read(id_reg[i], &v);
        printf("  %-4s (reg 0x%02X) = 0x%02X   expect 0x%02X\n", id_name[i], id_reg[i], v, id_expect[i]);
        if (!ok) fail("Read failed: the camera stopped answering mid-transfer (noise, weak pull-ups).");
        else if (v != id_expect[i] && i == 0)
            fail("Wrong product ID: bits are being misread (pull-ups, bus speed) or not an OV7670.");
        else if (v != id_expect[i])
            warn("Unexpected value: possible read errors or a different chip revision.");
    }

    // --- 2c: write a register, read it back, and SEE the effect with the pulse counter ---
    float before, after, unused;
    probe_pclk(100, &before, &unused);
    sccb_write(REG_CLKRC, 0x81);                 // internal clock divider: /1 -> /2
    vTaskDelay(pdMS_TO_TICKS(300));
    uint8_t back = 0;
    sccb_read(REG_CLKRC, &back);
    probe_pclk(100, &after, &unused);
    printf("  CLKRC: wrote 0x81, read back 0x%02X\n", back);
    printf("  Effect: PCLK %.3f -> %.3f MHz   (expect it to halve)\n", before, after);
    if (back != 0x81) fail("The write did not stick: unreliable bus (pull-ups, speed, wire length).");
    else if (!near(after, before / 2, 15))
        fail("Register accepted but the clock did not halve: the bus talks to something, "
             "but the sensor is not obeying. Power-cycle the camera.");
    sccb_write(REG_CLKRC, 0x80);                 // back to the default
}

// ===================== STEP 3 =====================
static void step3_qqvga(void)
{
    step_title(3, "Reset the camera and load the QQVGA register tables");

    sccb_write(REG_COM7, COM7_RESET);            // may report a failure: the chip resets mid-transfer
    vTaskDelay(pdMS_TO_TICKS(100));              // datasheet asks for >1 ms; be generous

    const reg_val_t *format = USE_GRAYSCALE ? ov7670_yuv : ov7670_rgb565;
    printf("  writing format table (%s) and QQVGA table...\n", USE_GRAYSCALE ? "YUV for grayscale" : "RGB565");
    int bad = sccb_write_table(format) + sccb_write_table(ov7670_qqvga);
    int mismatches = sccb_verify_table(format) + sccb_verify_table(ov7670_qqvga);
    printf("  failed writes: %d   read-back mismatches: %d   (expect 0 and 0)\n", bad, mismatches);
    if (bad || mismatches)
        fail("Some registers did not stick: lower SCCB_HZ to 50000, check pull-ups, shorten SIOC/SIOD.");

    vTaskDelay(pdMS_TO_TICKS(500));              // new timing + auto exposure settle

    float raw, filtered;
    probe_pclk(100, &raw, &filtered);
    float extra_pct = (raw - filtered) / filtered * 100.0f;
    printf("  PCLK      : %.3f MHz   (expect ~%.2f)   extra edges %.1f%%\n", raw, QQVGA_PCLK_MHZ, extra_pct);
    if (!near(raw, QQVGA_PCLK_MHZ, 15)) warn("PCLK not at the expected rate: CLKRC/COM14 may not have applied.");
    if (extra_pct > 2.0f) warn("Extra short pulses on PCLK (ringing): see the jumper-wire tips.");

    frame_timing_t t = probe_frame_timing(3);
    if (!t.ok) {
        fail("VSYNC disappeared after configuration: the sensor may have hung. Power-cycle it.");
        return;
    }
    printf("  Frames    : %.1f per second   (expect ~%.1f)\n", t.fps, QQVGA_FPS);
    printf("  Lines     : %.1f per frame    (expect 120)\n", t.lines_per_frame);
    printf("  Bytes     : %.1f per line     (expect 320 = 160 pixels x 2 bytes)\n", t.bytes_per_line);
    if (t.lines_per_frame < 119.5f)
        fail("Fewer than 120 lines: the QQVGA registers did not take effect (see read-back above), "
             "or HREF pulses are being missed.");
    else if (t.lines_per_frame > 120.5f)
        warn("More than 120 lines: extra lines at the bottom are simply ignored by the capture. "
             "Way more (480) means the scaling registers did not apply.");
    if (fabsf(t.bytes_per_line - 320) > 0.5f)
        fail("Not 320 bytes per line: extra/missing PCLK edges. The DMA will see shifted lines. "
             "Fix wiring (jumper-wire tips) before step 4.");
}

// ===================== STEP 4 =====================
static void count_bits(const uint8_t *raw, long bit_ones[8], long equal[8][8])
{
    for (int i = 0; i < CAM_BYTES_PER_FRAME; i++) {
        for (int b = 0; b < 8; b++) {
            int bit_b = (raw[i] >> b) & 1;
            bit_ones[b] += bit_b;
            for (int c = b + 1; c < 8; c++)
                if (bit_b == ((raw[i] >> c) & 1)) equal[b][c]++;
        }
    }
}

static bool grab(const char *what)
{
    int64_t t0 = esp_timer_get_time();
    int got = capture_frame(frame, 1000);
    int ms = (int)((esp_timer_get_time() - t0) / 1000);
    if (got == FRAME_PIXELS) {
        printf("  %s: %d/%d pixels in %d ms\n", what, got, FRAME_PIXELS, ms);
        return true;
    }
    if (got < 0) {
        fail("No VSYNC seen while waiting to start the capture.");
    } else {
        printf("  %s: only %d/%d pixels arrived (%d ms)\n", what, got, FRAME_PIXELS, ms);
        capture_debug_dump();
        fail("Incomplete frame. 0 pixels = DMA never ran (check step 3 passed, PCLK/HREF wires). "
             "Some pixels = timing problem; send this output to whoever is helping you.");
    }
    return false;
}

static void step4_capture(void)
{
    step_title(4, "Grab frames with I2S0 + DMA and check what is inside");

    if (!capture_init()) {
        fail("Could not allocate the 76.8 KB DMA buffer.");
        return;
    }
    printf("  DMA buffer OK. Largest free DMA-capable block now: %u bytes\n",
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));

    long bit_ones[8] = { 0 };
    long equal[8][8] = { { 0 } };

    // --- 4a: built-in colour-bar test pattern: a known image, independent of lens and light ---
    printf("\n  4a) colour-bar test pattern\n");
    sccb_write(REG_SCALING_XSC, 0x3A | XSC_TEST_BAR);
    vTaskDelay(pdMS_TO_TICKS(400));
    if (!grab("pattern frame")) return;
    count_bits(frame, bit_ones, equal);

    int changed_rows = 0;                         // bars are vertical, so every row should match the one above
    for (int row = 1; row < FRAME_H; row++) {
        long diff = 0;
        for (int i = 0; i < CAM_BYTES_PER_LINE; i++)
            diff += abs(frame[row * CAM_BYTES_PER_LINE + i] - frame[(row - 1) * CAM_BYTES_PER_LINE + i]);
        if (diff / CAM_BYTES_PER_LINE > 6) changed_rows++;
    }
    printf("  rows that differ from the row above: %d of %d   (expect 0)\n", changed_rows, FRAME_H - 1);
    if (changed_rows > 2)
        fail("Rows of the test pattern do not match: lines are shifted by extra/missing PCLK edges. "
             "Shorten/separate the PCLK wire; see the jumper-wire tips.");

    printf("  brightness of the 8 bars, left to right (expect 8 clearly different steps):\n");
    for (int bar = 0; bar < 8; bar++) {
        long sum = 0;
        for (int row = 0; row < FRAME_H; row++)
            for (int col = bar * 20; col < bar * 20 + 20; col++) sum += luma(frame, row * FRAME_W + col);
        int level = sum / (FRAME_H * 20);
        printf("    bar %d %3d ", bar + 1, level);
        for (int k = 0; k < level / 8; k++) putchar('#');
        putchar('\n');
    }
    ascii_art(frame);
    sccb_write(REG_SCALING_XSC, 0x3A);            // test pattern off

    // --- 4b: a real image ---
    printf("\n  4b) real image (point the camera at something with contrast)\n");
    vTaskDelay(pdMS_TO_TICKS(500));
    if (!grab("camera frame")) return;
    count_bits(frame, bit_ones, equal);

#if USE_GRAYSCALE
    float m0, s0, m1, s1;
    byte_stats(frame, 0, &m0, &s0);
    byte_stats(frame, 1, &m1, &s1);
    printf("  even bytes: mean %5.1f spread %5.1f   |   odd bytes: mean %5.1f spread %5.1f\n", m0, s0, m1, s1);
    // Colour bytes (U, V) sit near 128 with little spread; brightness (Y) wanders far more.
    int y_guess = (s0 + fabsf(m0 - 128) >= s1 + fabsf(m1 - 128)) ? 0 : 1;
    printf("  brightness (Y) looks like the %s bytes; Y_BYTE is set to %d\n", y_guess ? "odd" : "even", Y_BYTE);
    if (y_guess != Y_BYTE)
        warn("If the live image looks flat grey, change Y_BYTE in main.c to the other value "
             "(this guess is unreliable when pointing at a plain grey surface).");
#endif

    long total = 2L * CAM_BYTES_PER_FRAME;        // bytes counted over both frames
    printf("  data bit activity over both frames (%% of bytes with that bit = 1):\n   ");
    for (int b = 0; b < 8; b++) printf(" D%d %4.1f%%", b, 100.0 * bit_ones[b] / total);
    printf("\n");
    for (int b = 0; b < 8; b++) {
        if (bit_ones[b] == 0 || bit_ones[b] == total) {
            char msg[100];
            snprintf(msg, sizeof msg, "D%d never changed in two full frames: loose or misplaced wire.", b);
            fail(msg);
        }
        for (int c = b + 1; c < 8; c++)
            if (equal[b][c] == total && bit_ones[b] > 0 && bit_ones[b] < total) {
                char msg[100];
                snprintf(msg, sizeof msg, "D%d and D%d always equal: wires touching or doubled up.", b, c);
                fail(msg);
            }
    }
    printf("  mean brightness %.0f of 255\n", mean_luma(frame));
    ascii_art(frame);

    // --- 4c: does it react to light? ---
    printf("\n  4c) LIGHT TEST: for the next 10 s, cover the lens with your hand, then uncover it.\n");
    float lo = 255, hi = 0;
    int64_t end = esp_timer_get_time() + 10000000;
    while (esp_timer_get_time() < end) {
        if (capture_frame(frame, 1000) == FRAME_PIXELS) {
            float m = mean_luma(frame);
            if (m < lo) lo = m;
            if (m > hi) hi = m;
            printf("    brightness %3.0f ", m);
            for (int k = 0; k < (int)m / 4; k++) putchar('#');
            putchar('\n');
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    printf("  brightness range during the test: %.0f .. %.0f\n", lo, hi);
    if (hi - lo < 25) warn("Brightness barely changed. Lens cap on? Hand not fully over the lens?");
}

// ===================== STEP 5 =====================
static void step5_stream(void)
{
    step_title(5, "Live stream: run  python tools/viewer.py --port <PORT>");
    printf("  sending %s frames, %d bytes each. Status every 5 s.\n",
           USE_GRAYSCALE ? "grayscale" : "RGB565", FRAME_PIXELS * (USE_GRAYSCALE ? 1 : 2));

    int sent = 0, incomplete = 0;
    int64_t t_status = esp_timer_get_time();
    int64_t us_capture = 0, us_convert = 0, us_send = 0;   // where the time goes (status line)
    while (1) {
        int64_t ta = esp_timer_get_time();
        int got = capture_frame(frame, 1000);
        int64_t tb = esp_timer_get_time();
        us_capture += tb - ta;
        if (got == FRAME_PIXELS) {
#if USE_GRAYSCALE
            for (int i = 0; i < FRAME_PIXELS; i++)    // keep only Y; safe in place since i <= 2i
                frame[i] = frame[2 * i + Y_BYTE];
            int64_t tc = esp_timer_get_time();
            us_convert += tc - tb;
            send_frame(frame, FRAME_W, FRAME_H, FMT_GRAY);
            us_send += esp_timer_get_time() - tc;
#else
            send_frame(frame, FRAME_W, FRAME_H, FMT_RGB565);
            us_send += esp_timer_get_time() - tb;
#endif
            sent++;
        } else {
            incomplete++;
        }

        int64_t now = esp_timer_get_time();
        if (now - t_status > 5000000) {
            float span = (float)(now - t_status);
            printf("[status] %.1f frames/s sent, %d incomplete captures\n",
                   sent * 1e6f / span, incomplete);
            printf("[status] time: capture %.0f%% (DMA wait) | convert %.0f%% | serial send %.0f%%\n",
                   us_capture * 100.0f / span, us_convert * 100.0f / span, us_send * 100.0f / span);
            printf("[status] heap: %u free, %u lowest ever, %u largest block; frame buffer %d bytes\n",
                   (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                   (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT),
                   (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                   CAM_BYTES_PER_FRAME);
            sent = 0;
            incomplete = 0;
            us_capture = us_convert = us_send = 0;
            t_status = now;
        }
        vTaskDelay(1);                                // let background tasks run (keeps the watchdog calm)
    }
}

// ===================== program start =====================
void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(500));                   // let the USB-serial link settle

    // UART driver on the console port: needed for uart_write_bytes() (binary frames).
    // printf() keeps working alongside it.
    uart_driver_install(UART_NUM_0, 1024, 0, 0, NULL, 0);   // port, rx buffer, tx buffer (0 = write directly), no event queue
    uart_set_baudrate(UART_NUM_0, SERIAL_BAUD);              // same as sdkconfig.defaults; repeated in case that file was not applied

    printf("\n\nOV7670 bring-up | XCLK %d MHz | SCCB %d kHz | %s | steps 1..%d\n",
           XCLK_HZ / 1000000, SCCB_HZ / 1000, USE_GRAYSCALE ? "grayscale" : "RGB565", RUN_UP_TO_STEP);
    printf("RAM: %u bytes free, largest DMA-capable block %u bytes (need 76,800)\n",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA));

    frame = heap_caps_malloc(CAM_BYTES_PER_FRAME, MALLOC_CAP_8BIT);
    if (frame == NULL) stop_here("Out of memory for the frame buffer");

    // All camera outputs are ESP32 inputs, with no pull resistors (the camera drives them).
    gpio_config_t inputs = {
        .pin_bit_mask = (1ULL << PIN_D0) | (1ULL << PIN_D1) | (1ULL << PIN_D2) | (1ULL << PIN_D3) |
                        (1ULL << PIN_D4) | (1ULL << PIN_D5) | (1ULL << PIN_D6) | (1ULL << PIN_D7) |
                        (1ULL << PIN_PCLK) | (1ULL << PIN_HREF) | (1ULL << PIN_VSYNC),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&inputs);
    probe_init();

    step1_clock_and_wires();  end_step(1);
    step2_registers();        end_step(2);
    step3_qqvga();            end_step(3);
    step4_capture();          end_step(4);
    step5_stream();
}
