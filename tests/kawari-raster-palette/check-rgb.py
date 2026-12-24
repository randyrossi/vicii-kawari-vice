#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Check every visible row in an unfiltered PAL live-backend RGB test capture.

Requires Pillow. Accepts PNG or PPM, at 1x1 or 2x2, with normal PAL borders.
Use neutral controls: saturation/contrast/brightness/tint 1000, gamma 2800.
Indexed screenshots are not live-backend captures and are unsuitable here.
"""
import argparse
from PIL import Image

def check(path):
    image = Image.open(path).convert("RGB")
    scale = image.width // 704
    if scale not in (1, 2) or image.size != (704 * scale, 272 * scale):
        raise ValueError("Expected a 704x272 or 1408x544 PAL live-backend capture")
    maximum = 0.0
    for row in range(200):
        for x, red, blue in ((264, row % 64, 8), (440, 63 - row % 64, 48)):
            expected = (red * 255 / 63, (row // 64 * 16) * 255 / 63, blue * 255 / 63)
            actual = image.getpixel((x * scale, (35 + row) * scale))
            error = max(abs(a - b) for a, b in zip(actual, expected))
            if error > 2.01:
                raise ValueError("Row %d at x=%d: got %s, expected %s (error %.3f)" %
                                 (row, x, actual, expected, error))
            maximum = max(maximum, error)
    return maximum

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture")
    args = parser.parse_args()
    print("PASS: all 200 source rows; max channel error %.3f" % check(args.capture))
