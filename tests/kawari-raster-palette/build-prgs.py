#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Reassemble the checked-in native regression programs (requires py65)."""
from pathlib import Path
import hashlib
from assemble import assemble

root = Path(__file__).resolve().parent
for name in ("palette-rgb", "palette-yuv", "palette-static"):
    start, code, _ = assemble(root / (name + ".asm"), root)
    program = start.to_bytes(2, "little") + code
    target = root / (name + ".prg")
    if target.exists() and target.read_bytes() != program:
        raise SystemExit("Source does not reproduce " + target.name)
    target.write_bytes(program)
    print(target.name, len(program), hashlib.sha256(program).hexdigest())
