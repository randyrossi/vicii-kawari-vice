# Kawari scanline palette regression (issue #5)

These are standalone, silent 6510 test programs for `x64sc`. They use the
320x200x16 mode and hold the framebuffer indices constant while writing palette
registers on every visible raster line. No assets or disk images are needed.

## Run the native test

Open `palette-rgb.prg` with `x64sc` in PAL mode. It has a BASIC `SYS 2064` stub.
For example, from the repository root:

```sh
x64sc -default -pal -VICIIfilter 0 -autostart tests/kawari-raster-palette/palette-rgb.prg
```

The display contains two halves. Each half reuses a single palette index but
has a 200-row color ramp, giving 400 distinct foreground colors in one frame.
With the original frame-level palette behavior, each half is a solid color.
The RGB program writes on input raster lines 52..251: RGB/DVI displays the
buffered pixel indices from source lines 51..250 through those palettes.
Composite/YUV uses its native line directly, so the YUV test still writes on
lines 51..250. A 400-color count alone does not detect a one-line offset.
Inspect the live display: the standard indexed screenshot path is not changed
by this patch and is not a suitable oracle for the live renderer.

For an explicit negative control, set the diagnostic resource from the monitor:

```text
resourceset "VICIIKawariRasterPalette" "0"
x
```

Set it back to `"1"` to restore the fix (the default).

`palette-yuv.prg` tests the YUV palette registers with two grayscale ramps. Use
the monitor command `resourceset "VICIIKawariYUV" "1"` before starting it.
`palette-static.prg` displays the same two framebuffer halves with constant
palettes as a control. The programs also run under NTSC, though its viewport
crops some of the lowest visible rows.

The corresponding `.asm` files are included alongside each PRG. To reproduce
all three binaries with Python 3 and the `py65` package:

```sh
python3 tests/kawari-raster-palette/build-prgs.py
```

The script verifies that assembly reproduces each checked-in binary and prints
its SHA-256. `assemble.py` is the small directive frontend used for this test;
it delegates instruction encoding to py65.

To check all 200 RGB rows in an exported live-backend PNG/PPM (Pillow required):

```sh
python3 tests/kawari-raster-palette/check-rgb.py live.png
```

Use PAL, normal borders, unfiltered output, 1x1 or 2x2, saturation/contrast/
brightness/tint 1000 and gamma 2800. The checker verifies both halves against
their DAC values on every source row, including the first and last rows.
It rejects the previous native-row RGB palette mapping even though that
mapping also produces 400 distinct foreground colors.

## Automated converter test

After configuring VICE, run this from the source root, passing the build root:

```sh
bash tests/kawari-raster-palette/run-render-test.sh /path/to/configured-build
```

`CC` may select a compiler, for example `CC=gcc`. The test links the production
1x1, 2x2, Scale2x and five PAL/NTSC CRT converters directly. It requires no GUI,
screenshot driver, external images, or extra C libraries. Assertions remain
enabled even when VICE's configuration defines `NDEBUG`.

It checks exact row colors for the 400-color case, doubled output, changing
background colors on blank scanlines, cropped source coordinates, invalid-row
fallback, and the no-snapshot fallback. The CRT checks require row-dependent
luma to survive conversion and compare constant-palette output with and without
row palettes byte for byte.

The native programs exercise register writes and raster timing; the host test
exercises the live conversion independently. Neither test claims cycle-exact
palette transitions within a single scanline. The fix samples the palette at
the end of each emulated input raster line and maps it to the preceding pixel
row for RGB/DVI, or the current row for composite/YUV. The host test also checks
that distinction and the PAL/NTSC frame-wrap mapping.

All new test sources are GPL-2.0-or-later.
