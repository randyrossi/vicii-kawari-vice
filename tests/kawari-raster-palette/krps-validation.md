# KRPS source-rebuild validation

The one-scanline RGB palette offset is fixed. The live renderer now associates
RGB output-time palettes with the preceding buffered source row, while keeping
composite/YUV on its native row. The source-rebuilt RGB demo matches the palette
sequence actually requested by the unmodified program on all 64,000 pixels,
within two eight-bit channel levels.

This remains validation of a **source rebuild**, not the unavailable released
`krps.d64` or a physical-board capture. The unmodified RGB program also has a
separate final-palette omission, described below.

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

The tested GTK3 build includes the RGB-delay follow-up in this branch. The prior
capture was made at `3ffab316e3a03070d8eb901740e88623edb764d9`.
Tests use PAL, unfiltered 1x1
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

## RGB alignment fix and results

The hardware [DVI line buffer](https://github.com/randyrossi/vicii-kawari/blob/914f725b682bc7922de4609b43d140caa0aa06fb/hdl/hires_dvi_sync.v#L142-L148)
keeps pixel indices one native raster line behind. The
[RGB lookup consumes the buffered index](https://github.com/randyrossi/vicii-kawari/blob/914f725b682bc7922de4609b43d140caa0aa06fb/hdl/vicii.v#L1074-L1087),
whereas composite consumes the native index. Latching both modes to the current
source row was therefore incorrect. The fix maps an RGB palette sampled on
input line L to source row L-1 (wrapping by chip height); composite keeps row L.
It is independent of KRPS and changes no CPU, IRQ, DMA or application bytes.

Before this correction, rows 1..199 used the preceding palette and the RGB
image was visibly striped (mean absolute channel error 25.415 against the
same-row asset reference). After correction:

- Rows 0..198 match their own bitmap-row palette within two channel levels.
- All 200 rows / 64,000 pixels match the program-derived DMA reference within
  two channel levels: maximum 2.000, mean 0.764.
- Against the ideal asset reference that assumes all 200 palettes are loaded,
  mean error is 0.813 and 99.53125% of pixels are within two channel levels.
  All larger discrepancies are confined to the last bitmap row.
- The updated 400-color RGB test uses the hardware's buffered-line timing.
  A checker verifies both halves on every row, including rows 0 and 199, at
  1x1 and 2x2. It passes this build and rejects the preceding build, which also
  produced 400 colors but attached them to the wrong rows.
- Native PAL unfiltered/CRT/Scale2x, YUV and NTSC checks pass. The automated C
  converter tests pass, including RGB/composite row mapping and PAL/NTSC wrap.

### Separate omission in the unchanged KRPS RGB program

The upstream RGB routine starts Y at 50 and makes 200 DMA requests, reading
lookup-table entries 50..249. Entries 50 and 51 both select `$8000` (palette 0);
entry 249 selects `$B180` (palette 198). Palette 199 at `$B1C0` is in table entry
250, which the loop never reaches. The final bitmap row consequently retains
palette 198. This follows from the unchanged assembled code and lookup table,
not an emulator-side replacement. The test leaves that behavior intact and
compares against the palette sequence the program actually requests.

The artifact reference (all 200 distinct palette rows) and the program-derived
reference are both included so this limitation is visible.

The HSV version also gains per-row colors and produces a recognizable image,
and its post-fix capture is byte-identical to the preceding build. No
pixel-exact HSV color or timing claim is made. It was not compared
against a physical Kawari capture.

### RGB: fix disabled

![Source-rebuilt KRPS RGB with fix disabled](krps-rgb-disabled.png)

### RGB: fix enabled, with corrected row alignment

![Source-rebuilt KRPS RGB with fix enabled](krps-rgb-enabled.png)

### Reference for the palette sequence requested by the unchanged program

![Decoded rebuilt KRPS RGB program reference](krps-rgb-program-reference.png)

### Ideal same-row reference including palette 199

![Decoded rebuilt KRPS RGB reference](krps-rgb-reference.png)

### HSV/YUV: fix enabled

![Source-rebuilt KRPS HSV in YUV mode with fix enabled](krps-hsv-enabled.png)
