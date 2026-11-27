// ov7670_regs.h - the OV7670 register map (only what we use) and the init tables.
//
// How to read a line like {REG_COM7, 0x04}: "write 0x04 into register 0x12".
// 0x04 = binary 0000 0100 -> only bit 2 is set -> bit 2 of COM7 means "RGB output".
//
// Where the numbers come from: the OV7670 datasheet (register meanings) and
// OmniVision's "OV7670 Implementation Guide" (QQVGA window/scaling values).
// "Reference value" in a comment = an undocumented value everyone copies from that guide.
// "Reserved bit kept" = we keep a reserved bit at its factory default, a professional habit.
#pragma once
#include "cam.h"

// ===================== register addresses =====================
// identity (read-only)
#define REG_PID     0x0A  // product ID, reads 0x76 on an OV7670
#define REG_VER     0x0B  // version, reads 0x73
#define REG_MIDH    0x1C  // manufacturer ID high byte, reads 0x7F
#define REG_MIDL    0x1D  // manufacturer ID low byte, reads 0xA2

// clock and output pins
#define REG_CLKRC   0x11  // internal clock = XCLK / (bits[5:0] + 1)
#define REG_COM2    0x09  // bits[1:0] = output pin drive strength (00 = 1x weakest ... 11 = 4x)
#define REG_COM10   0x15  // polarity options for VSYNC / HREF / PCLK (we keep defaults)

// output format
#define REG_COM7    0x12  // bit7 = soft reset, bit2 = RGB (0 = YUV), bit1 = colour-bar test
#define REG_COM15   0x40  // bits[7:6] = output range, bits[5:4] = RGB565 vs RGB555
#define REG_RGB444  0x8C  // bit1 = RGB444 mode (we keep it off)
#define REG_TSLB    0x3A  // bit3 = YUV byte order (with COM13 bit0), bit0 = auto output window
#define REG_COM13   0x3D  // bit7 = gamma, bit6 = auto UV saturation, bit0 = UV swap
#define REG_MTX1    0x4F  // colour matrix coefficients 1..6 (RGB conversion), 0x4F..0x54
#define REG_MTX2    0x50
#define REG_MTX3    0x51
#define REG_MTX4    0x52
#define REG_MTX5    0x53
#define REG_MTX6    0x54

// resolution: downscale 640x480 -> 160x120
#define REG_COM3              0x0C  // bit2 = enable the downscaler (DCW)
#define REG_COM14             0x3E  // bit4 = manual scaling + PCLK divider on, bits[2:0] = PCLK divider
#define REG_SCALING_XSC       0x70  // horizontal scale factor; bit7 = test pattern select bit
#define REG_SCALING_YSC       0x71  // vertical scale factor;   bit7 = test pattern select bit
#define REG_SCALING_DCWCTR    0x72  // downsample: bits[5:4] vertical, bits[1:0] horizontal (10 = /4)
#define REG_SCALING_PCLK_DIV  0x73  // DSP clock divider, bits[2:0] (010 = /4), must match COM14
#define REG_SCALING_PCLK_DELAY 0xA2 // pixel clock delay

// output window: which part of the sensor array is sent, and where HREF starts/stops
#define REG_HSTART  0x17  // horizontal start, high 8 bits
#define REG_HSTOP   0x18  // horizontal stop, high 8 bits
#define REG_HREF    0x32  // low bits of HSTART/HSTOP + HREF edge offset
#define REG_VSTART  0x19  // vertical start, high 8 bits
#define REG_VSTOP   0x1A  // vertical stop, high 8 bits
#define REG_VREF    0x03  // low bits of VSTART/VSTOP

// ===================== values used with COM7 =====================
#define COM7_RESET      0x80  // write this to reset every register to its default
#define COM7_COLOR_BAR  0x02  // overlay colour bars (not used; we use the SCALING_XSC bit instead)
#define XSC_TEST_BAR    0x80  // SCALING_XSC bit7 = 1 (with YSC bit7 = 0) -> 8 vertical colour bars

// ===================== init tables =====================
// Order of use in main.c:  reset -> format table -> ov7670_qqvga.

// Grayscale: the camera sends YUV422 as  Y0 U0 Y1 V0 ...  and we keep only the Y bytes.
static const reg_val_t ov7670_yuv[] = {
    {REG_COM7,   0x00},  // YUV output, VGA base timing, no test pattern
    {REG_RGB444, 0x00},  // RGB444 off
    {REG_COM15,  0xC0},  // full output range 0x00-0xFF (default value, written to be explicit)
    {REG_TSLB,   0x04},  // bit3 = 0 -> byte order Y U Y V; bit0 = 0 -> we set the window ourselves
    {TABLE_END,  0xFF},
};

// Colour: RGB565 = 16 bits per pixel, sent high byte first: RRRRRGGG GGGBBBBB
static const reg_val_t ov7670_rgb565[] = {
    {REG_COM7,   0x04},  // RGB output
    {REG_RGB444, 0x00},  // RGB444 off (so COM15 decides the RGB format)
    {REG_COM15,  0xD0},  // full range + RGB565
    {REG_TSLB,   0x04},  // we set the window ourselves
    {REG_MTX1,   0xB3},  // colour conversion matrix: reference values for RGB output
    {REG_MTX2,   0xB3},
    {REG_MTX3,   0x00},
    {REG_MTX4,   0x3D},
    {REG_MTX5,   0xA7},
    {REG_MTX6,   0xE4},
    {REG_COM13,  0xC8},  // gamma on + auto UV saturation (bit3 is reserved, kept at default 1)
    {TABLE_END,  0xFF},
};

// QQVGA 160x120 + slow, gentle clock for long jumper wires.
static const reg_val_t ov7670_qqvga[] = {
    {REG_CLKRC,   0x80},  // internal clock = 8 MHz / (1+1) = 4 MHz (bit7 reserved, kept at default 1)
    {REG_COM2,    0x00},  // weakest output drive: slower edges, less ringing on long wires
    {REG_COM3,    0x04},  // enable the downscaler
    {REG_COM14,   0x1A},  // manual scaling on, PCLK divided by 4  -> PCLK = 4 MHz / 4 = 1 MHz
    {REG_SCALING_XSC,  0x3A},  // reference horizontal scale; bit7 = 0 (no test pattern)
    {REG_SCALING_YSC,  0x35},  // reference vertical scale;   bit7 = 0
    {REG_SCALING_DCWCTR,   0x22},  // keep 1 of every 4 pixels and 1 of every 4 lines: 640x480 -> 160x120
    {REG_SCALING_PCLK_DIV, 0xF2},  // DSP clock / 4, same divider as COM14
    {REG_SCALING_PCLK_DELAY, 0x02},// reference pixel clock delay
    {REG_HSTART,  0x16},  // horizontal window for QQVGA (reference values) ...
    {REG_HSTOP,   0x04},
    {REG_HREF,    0xA4},
    {REG_VSTART,  0x02},  // vertical window for QQVGA (reference values) ...
    {REG_VSTOP,   0x7A},
    {REG_VREF,    0x0A},
    {TABLE_END,   0xFF},
};
