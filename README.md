# VIC-II Kawari Emulator

This is a fork of VICE emulator with VIC-II Kawari extensions added to the C64 emulator.  This is provided for development purposes.

## Extended Features

These additions are supported:

* 64k of VRAM
* RGB & YUV Color register changes
* Extra hires video modes (160x200x16,320x200x16,640x200x4)
* 80 column video mode (requires 80COL-51200.PRG from util disk)
* DMA Transfer
* Block Copy/Fill
* Math Operations
* Badline suppression in hires modes for extra compute cycles

## Caveats

I make no guarantees on performance.  The extra hires display is always rendered whether it is visible or not (like the real device) and that likely takes more CPU.  So don't expect this to perform as well as the non-extended version.

## Debugging Kawari programs

Use `x64sc`; the Kawari extensions are only in the cycle exact VIC-II.

### Looking at VRAM from the monitor

The monitor has no memory space for the 64K of Kawari VRAM, and `save`
cannot write it to disk. There is a dump hook instead: in the monitor, write
a value with bit 7 set to `$D03F`, for example

    > d03f ff

and the whole VRAM (as `xxxx: 16 bytes` lines) followed by the 256 byte
register overlay is printed on VICE's standard output, so start VICE from
a terminal and redirect it to a file if you want to keep it:

    x64sc ... > vice-log.txt

`$FF` is a safe value to use: it does not change any Kawari register. (`$80`
arms a developer hook; see below.)

To turn the last dump in a log into a 64K binary file:

```python
import re, sys
# vramdump2bin.py LOG OUT.bin
vram = bytearray(65536)
line_re = re.compile(r'^([0-9a-f]{4}): ((?:[0-9a-f]{2} ){15}[0-9a-f]{2})\s*$')
for line in open(sys.argv[1]):
    m = line_re.match(line)
    if m:
        a = int(m.group(1), 16)
        vram[a:a + 16] = bytes.fromhex(m.group(2).replace(' ', ''))
open(sys.argv[2], 'wb').write(vram)
```

To look at a single byte without dumping everything, turn on side effects
so monitor reads reach the Kawari registers, set port 1's pointer and read
`$D03B`:

    sfx on
    > d039 00
    > d03a 10
    m d03b d03b
    sfx off

Without `sfx on`, `m d03b` shows the register, not VRAM. Auto increment
does not happen while the monitor has the CPU stopped, so set the pointer
again for each byte.

### Monitor writes to Kawari registers

A monitor write (`>`) to a VIC-II register is applied twice. That is
harmless for most registers, but it means the `VIC2` unlock sequence cannot
be typed in the monitor: the second `I` resets it. Let your program unlock
the extensions; after that, monitor writes to the Kawari registers work.

Note also that `>` writes its bytes to consecutive addresses, so
`> d03f 56 49 43 32` writes `$D03F`, `$D040`, ... not four times to `$D03F`.

### Differences from the real device

* Snapshots (`.vsf`) do not save the Kawari VRAM, registers or unlock state.
  After loading one, VRAM is not what it was when it was saved.
* On the real device, bit 7 of `$D03F` disables the extensions. Here it is
  used as an escape for developer hooks instead: writing `$80` and then `0`
  or `1` to `$D03F` tries to load a file from a hard coded path into VRAM.
  Avoid writing `$80` to `$D03F`.
* Builds from before 1 October 2026 returned the values last written when
  `$D02F`-`$D034` were read while the extensions were locked. The real
  device, and current builds, return `$FF` for all Kawari registers until
  `VIC2` has been written to `$D03F`.
## Color

The emulator can support either RGB or YUV color schemes but not both at the same time.  Test analog/digital color schemes using:

      -VICIIkawaricolor <rgb|yuv>
