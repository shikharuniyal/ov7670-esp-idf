// cam.h - shared constants and the function list of every module.
#pragma once
#include <stdint.h>
#include <stdbool.h>

// ---------------- image geometry ----------------
#define FRAME_W              160   // QQVGA width in pixels
#define FRAME_H              120   // QQVGA height in pixels
#define CAM_BYTES_PER_PIXEL  2     // the sensor ALWAYS sends 2 bytes per pixel (YUV422 or RGB565)
#define CAM_BYTES_PER_LINE   (FRAME_W * CAM_BYTES_PER_PIXEL)   // 320 bytes per line
#define CAM_BYTES_PER_FRAME  (CAM_BYTES_PER_LINE * FRAME_H)    // 38,400 bytes per frame

// ---------------- xclk.c : master clock ----------------
void xclk_start(int freq_hz);                // start a square wave on PIN_XCLK

// ---------------- sccb.c : camera registers ----------------
#define OV7670_ADDR   0x21                   // 7-bit bus address (0x42 write / 0x43 read in the datasheet)
#define TABLE_END     0xFF                   // marks the end of a register table

typedef struct {
    uint8_t reg;                             // register address inside the camera
    uint8_t val;                             // value to write there
} reg_val_t;

bool sccb_init(int bus_hz);                  // set up the I2C bus; true on success
int  sccb_scan(uint8_t *found, int max);     // list every address that answers; returns how many (-1 = bus stuck)
bool sccb_write(uint8_t reg, uint8_t val);   // write one register; true if the camera acknowledged
bool sccb_read(uint8_t reg, uint8_t *val);   // read one register; true on success
int  sccb_write_table(const reg_val_t *t);   // write a whole table; returns number of failed writes
int  sccb_verify_table(const reg_val_t *t);  // read a table back; returns number of mismatches

// ---------------- probe.c : measuring signals without an oscilloscope ----------------
typedef struct {
    bool  ok;                // false = no VSYNC pulses seen
    float fps;               // frames per second
    float lines_per_frame;   // HREF pulses per frame
    float bytes_per_line;    // PCLK rising edges while HREF is high, per line
} frame_timing_t;

typedef struct {
    float pct_high[11];      // % of samples that read 1: D0..D7, PCLK, HREF, VSYNC
    bool  same[8][8];        // same[i][j]: data bit i was ALWAYS equal to data bit j
} pin_census_t;

void probe_init(void);                                       // create the pulse counters
void probe_pclk(int window_ms, float *raw_mhz, float *filtered_mhz); // PCLK frequency, raw and glitch-filtered
frame_timing_t probe_frame_timing(int frames);               // measure over whole frames
void probe_pin_census(pin_census_t *out, int samples);       // sample all camera pins at random times

// ---------------- capture.c : frame grabber ----------------
bool capture_init(void);                                     // route pins, set up I2S0 + DMA
int  capture_frame(uint8_t *out, int timeout_ms);            // grab one frame (38,400 bytes);
                                                             // returns pixels received (19,200 = complete)
void capture_debug_dump(void);                               // print the first DMA words (for troubleshooting)
