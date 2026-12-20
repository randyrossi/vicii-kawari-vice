# KRPS source-rebuild validation

The frame-wide palette problem is improved, but this is **not yet a complete
validation of issue #5**. The source-rebuilt RGB demo still has a one-scanline
palette alignment error. The PR should remain a draft pending investigation.

## Provenance and limits

The original `krps.d64` download could not be retrieved. Its historical upstream
[download page reference](https://github.com/randyrossi/vicii-kawari/blob/164c433b3bb495eede8c636f2eb377ad19a48e20/disks/README.md)
points to `http://accentual.com/vicii-kawari/downloads/prog`; that server timed
out from both test hosts. The current GitHub releases omit this disk, and an
archive availability lookup returned no saved copy of its download URL.

This test therefore uses **`krps-rebuilt.d64`**, built from the public
[KRPS source and input image](https://github.com/randyrossi/vicii-kawari/tree/914f725b682bc7922de4609b43d140caa0aa06fb/disks/demo/krps)
at hardware-repository revision `914f725b682bc7922de4609b43d140caa0aa06fb`.
It is not claimed to be byte-identical to the original released disk or to the
file used by the issue reporter.

- Both 6510 programs and their two include files were assembled unchanged with
  ACME. Source files were verified against their upstream Git blob hashes.
- The input photograph, Java converter, Python median-cut quantizer and
  `rgb2hsv.c` are the upstream versions. The Java launcher's Python interpreter
  path was adapted from `/usr/bin/python` to `python3`; the conversion algorithm
  was unchanged. Conversion used Java 21, NumPy 2.5.5, scikit-image 0.26.0 and
  Pillow 13.0.0. These tool versions can affect regenerated asset bytes.
- Assets have the expected sizes: bitmap 32,000 bytes, RGB palettes 12,800 bytes,
  HSV palettes 9,600 bytes. Two load-address bytes were prepended to the disk
  files as in the upstream Makefile. VICE `c1541` assembled the disk.
- The rebuilt disk SHA-256 is
  `c333b60a262bc5afbfade1c517597cac8644389572d7fb711c6718bc5a9c30cc`.
- The assembled RGB PRG SHA-256 is
  `f006b643a01d1714ebb1794aa71e6b5fe000d48160a4ffb4c05975d15bca9f90`;
  the HSV PRG SHA-256 is
  `e08f4962cb9cc75b96c322449a764fb9ca81d08582111a5be2d70b1bcb5b4d45`.

## Test conditions

The 13 production source files in the tested GTK3 build match PR commit
`3ffab316e3a03070d8eb901740e88623edb764d9`. Tests use PAL, unfiltered 1x1
conversion, RGB or YUV color mode as appropriate, saturation/contrast/brightness/
tint 1000 and gamma 2800.

The rebuilt disk stays attached to device 8. The unmodified program loads its
bitmap and palette files through the KERNAL virtual device; true-drive emulation
is disabled. A monitor breakpoint stops at the 11th raster IRQ entry, after ten
completed image frames. A local GNU-ld wrapper observes the completed GUI
backend call to `video_canvas_render()` and saves its pixels. It changes no
emulated state or production rendering function and is not part of the PR.
The standard indexed screenshot path was not used.

`VICIIKawariRasterPalette=0` is the negative control; `1` enables the fix.
Color counts below cover only the native 320x200 picture, excluding borders.

| Program / output mode | Fix disabled | Fix enabled |
| --- | ---: | ---: |
| `krps-rgb` / RGB | 16 colors | 1,425 colors |
| `krps-hsv` / YUV | 16 colors | 1,240 colors |

The counts confirm that row-specific palettes reach the live display. They do
not establish correct timing or hardware-equivalent colors.

## Remaining RGB alignment error

An independent reference image was reconstructed directly from the rebuilt
bitmap nibbles and corresponding row palettes, scaling six-bit RGB channels to
eight bits. With the fix enabled, rows 1 through 199 match the **previous**
palette row instead of their own; row 0 uses palette 0. Every pixel matches
that previous-row interpretation within two eight-bit channel levels (maximum
channel difference 1.953, mean 0.778).

Against the intended same-row reference, only 6.3125% of pixels are within two
levels in every channel. Mean absolute channel error improves from 45.291 with
the fix disabled to 25.415 enabled, but the RGB image remains visibly striped.
This residual timing/alignment discrepancy needs investigation; this test does
not establish whether its cause is palette latching, IRQ/DMA timing, or the
hires line-buffer model.

The HSV version also gains per-row colors and produces a recognizable image,
but no pixel-exact HSV color or timing claim is made. It was not compared
against a physical Kawari capture.

### RGB: fix disabled

![Source-rebuilt KRPS RGB with fix disabled](krps-rgb-disabled.png)

### RGB: fix enabled, with remaining row alignment error

![Source-rebuilt KRPS RGB with fix enabled](krps-rgb-enabled.png)

### Intended same-row reference from the rebuilt bitmap and palettes

![Decoded rebuilt KRPS RGB reference](krps-rgb-reference.png)

### HSV/YUV: fix enabled

![Source-rebuilt KRPS HSV in YUV mode with fix enabled](krps-hsv-enabled.png)
