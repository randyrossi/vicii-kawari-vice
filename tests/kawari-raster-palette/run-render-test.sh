#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
set -euo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
build="$(cd "${1:?Pass a configured VICE build directory}" && pwd)"
test -f "$build/src/config.h"
sources=("$root/tests/kawari-raster-palette/render-test.c")
for file in render1x1 render2x2 renderscale2x render1x1pal render1x1ntsc render2x2pal render2x2palu render2x2ntsc; do
    sources+=("$root/src/video/$file.c")
done
"${CC:-cc}" -std=c99 -O2 -Wall -Wextra -Wno-unused-parameter \
    -I"$build/src" -I"$root/src" -I"$root/src/video" \
    "${sources[@]}" -o "$build/kawari-render-test"
"$build/kawari-render-test"
