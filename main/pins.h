// pins.h - which ESP32 GPIO each OV7670 pin is wired to.
//
// Rule used: GPIO 34, 35, 36, 39 are INPUT-ONLY (no output driver, no pull-up),
// so they only get signals that flow camera -> ESP32 and that the camera drives itself.
// Anything the ESP32 must drive (XCLK, SDA, SCL) is on a normal pin.
// Avoided on purpose: 0, 2, 5, 12, 15 (boot strapping), 6-11 (flash chip),
// 16-17 (PSRAM on some boards), 21-22 (missing / LED on some Lolin boards).
#pragma once

// ---- 8-bit parallel data bus (camera -> ESP32), one byte per PCLK pulse ----
#define PIN_D0     36   // data bit 0 (least significant); input-only pin is fine
#define PIN_D1     39   // data bit 1; input-only pin
#define PIN_D2     34   // data bit 2; input-only pin
#define PIN_D3     35   // data bit 3; input-only pin
#define PIN_D4     32   // data bit 4
#define PIN_D5     33   // data bit 5
#define PIN_D6     25   // data bit 6
#define PIN_D7     26   // data bit 7 (most significant)

// ---- timing signals (camera -> ESP32) ----
#define PIN_PCLK   19   // pixel clock: one rising edge per data byte
#define PIN_HREF   23   // high while one image line's bytes are on D0-D7
#define PIN_VSYNC  27   // one short pulse between frames

// ---- signals the ESP32 drives ----
#define PIN_XCLK   4    // master clock out to the camera (needs an output pin)
#define PIN_SIOD   18   // SCCB data  = I2C SDA (open-drain, 4.7k pull-up to 3.3V)
#define PIN_SIOC   13   // SCCB clock = I2C SCL (open-drain, 4.7k pull-up to 3.3V)


#define servo_pan 16
#define servo_tilt 17

// ---- not connected to the ESP32 ----
// RESET -> 3.3V : reset is active-low, so holding it high means "run"
// PWDN  -> GND  : power-down is active-high, so holding it low means "powered on"
