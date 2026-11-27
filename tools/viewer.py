#!/usr/bin/env python3
"""viewer.py - live view of the OV7670 stream sent by the ESP32 firmware.

Usage
    python viewer.py --port COM5                      (Windows)
    python viewer.py --port /dev/ttyUSB0              (Linux)
    python viewer.py --port /dev/cu.usbserial-XXXX    (macOS)

Everything the ESP32 prints (the step 1-4 debug report, status lines) appears in this
terminal. Image packets appear in a window. Keys in the window: s = save PNG, q = quit.
Close any other serial monitor first: only one program can own the port.

Packet format sent by main.c (multi-byte numbers little-endian):
    AA 55 AA 55 | width u16 | height u16 | format u8 | pixels ... | checksum u16
    format 1 = grayscale, 1 byte per pixel
    format 2 = RGB565, 2 bytes per pixel, high byte first
    checksum = sum of the pixel bytes, keeping the low 16 bits
"""
import argparse
import os
import struct
import sys
import time

import numpy as np
import serial          # pip install pyserial
import cv2             # pip install opencv-python

MAGIC = b"\xAA\x55\xAA\x55"   # never appears in the ESP32's text output
HEADER_LEN = 9                # magic(4) + width(2) + height(2) + format(1)
FMT_GRAY, FMT_RGB565 = 1, 2


def decode(payload, w, h, fmt):
    """Turn raw packet bytes into an image array OpenCV can show."""
    if fmt == FMT_GRAY:
        return np.frombuffer(payload, dtype=np.uint8).reshape(h, w)
    v = np.frombuffer(payload, dtype=">u2").reshape(h, w).astype(np.uint32)  # big-endian 16-bit
    r = ((v >> 11) & 0x1F) * 255 // 31      # 5 bits red   -> 0..255
    g = ((v >> 5) & 0x3F) * 255 // 63       # 6 bits green -> 0..255
    b = (v & 0x1F) * 255 // 31              # 5 bits blue  -> 0..255
    return np.dstack([b, g, r]).astype(np.uint8)   # OpenCV expects B, G, R order


class StreamParser:
    """Splits the serial byte stream into text and image frames.

    feed(bytes) returns a list of events:
        ("text", str)                         - printable output from the ESP32
        ("frame", (w, h, fmt, payload))       - one complete, checksum-verified image
        ("bad", reason)                       - a damaged packet that was dropped
    """

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        events = []
        while True:
            start = self.buf.find(MAGIC)
            if start < 0:
                # No packet start: pass on complete text lines, keep the tail
                # (it might hold the first bytes of a magic sequence).
                newline = self.buf.rfind(b"\n")
                if newline >= 0:
                    events.append(("text", self._as_text(self.buf[:newline + 1])))
                    del self.buf[:newline + 1]
                if len(self.buf) > 8192:          # endless garbage (wrong baud rate?): drop it
                    del self.buf[:-3]
                return events
            if start > 0:                         # text before the packet
                events.append(("text", self._as_text(self.buf[:start])))
                del self.buf[:start]
            if len(self.buf) < HEADER_LEN:
                return events                     # wait for the rest of the header
            w, h, fmt = struct.unpack_from("<HHB", self.buf, 4)
            if fmt not in (FMT_GRAY, FMT_RGB565) or not (0 < w <= 640 and 0 < h <= 480):
                del self.buf[:1]                  # looked like a magic, but is not a real header
                continue
            n = w * h * (1 if fmt == FMT_GRAY else 2)
            total = HEADER_LEN + n + 2
            if len(self.buf) < total:
                return events                     # wait for the rest of the frame
            payload = bytes(self.buf[HEADER_LEN:HEADER_LEN + n])
            (checksum,) = struct.unpack_from("<H", self.buf, HEADER_LEN + n)
            del self.buf[:total]
            if int(np.frombuffer(payload, dtype=np.uint8).sum()) & 0xFFFF != checksum:
                events.append(("bad", "checksum mismatch, frame dropped"))
                continue
            events.append(("frame", (w, h, fmt, payload)))

    @staticmethod
    def _as_text(chunk):
        return bytes(chunk).decode("utf-8", errors="replace")


def save_png(img, folder):
    os.makedirs(folder, exist_ok=True)
    path = os.path.join(folder, time.strftime("ov7670_%Y%m%d_%H%M%S_") + f"{int(time.time() * 1000) % 1000:03d}.png")
    cv2.imwrite(path, img)
    return path


def main():
    ap = argparse.ArgumentParser(description="Live viewer for the ESP32 + OV7670 stream")
    ap.add_argument("--port", required=True, help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600, help="must match SERIAL_BAUD in main.c")
    ap.add_argument("--scale", type=int, default=4, help="window zoom factor (160x120 is tiny)")
    ap.add_argument("--save-dir", default="captures", help="where 's' saves PNG files")
    ap.add_argument("--headless", action="store_true",
                    help="no window: save every frame to --save-dir (useful for testing)")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    parser = StreamParser()
    print(f"[viewer] listening on {args.port} at {args.baud} baud. "
          f"Press the ESP32's EN/RST button to see the boot report.")

    window = "OV7670 (s = save, q = quit)"
    last_img = None
    frames, dropped, t_fps = 0, 0, time.time()
    if not args.headless:
        waiting = np.zeros((120 * args.scale, 160 * args.scale), dtype=np.uint8)
        cv2.putText(waiting, "waiting for frames...", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, 255, 2)
        cv2.imshow(window, waiting)

    try:
        while True:
            data = ser.read(ser.in_waiting or 1)
            for kind, item in parser.feed(data):
                if kind == "text":
                    sys.stdout.write(item)
                    sys.stdout.flush()
                elif kind == "bad":
                    dropped += 1
                    print(f"[viewer] {item}")
                else:
                    w, h, fmt, payload = item
                    last_img = decode(payload, w, h, fmt)
                    frames += 1
                    if args.headless:
                        save_png(last_img, args.save_dir)
                    else:
                        big = cv2.resize(last_img, (w * args.scale, h * args.scale),
                                         interpolation=cv2.INTER_NEAREST)   # keep pixels sharp
                        cv2.imshow(window, big)

            now = time.time()
            if now - t_fps >= 5.0 and frames:
                print(f"[viewer] {frames / (now - t_fps):.1f} frames/s shown, {dropped} dropped")
                frames, dropped, t_fps = 0, 0, now

            if not args.headless:
                key = cv2.waitKey(1) & 0xFF
                if key == ord("q"):
                    break
                if key == ord("s") and last_img is not None:
                    print(f"[viewer] saved {save_png(last_img, args.save_dir)}")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
