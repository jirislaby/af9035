#!/usr/bin/python3
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Extract the 8051 code that the driver uploads to the Micronas AVF 4910B
# video decoder (I2C 1:0x41) from ../blob.h, for disassembly.
#
# Decoder registers 0x8000-0x8fff are 16-bit words of the 8051 RAM, mapped at
# 0x1000-0x2fff (code and XDATA alike): register 0x8000 + n holds bytes
# 0x1000 + 2n and 0x1000 + 2n + 1, swapped (the low byte of the register value
# is the first one). Below 0x1000, there is the decoder's ROM (not available).
# 0x1000 holds 02 14 00 = LJMP 0x1400, the startup code.
#
# The output file starts at address 0x1000.
#
# Usage: avf-code.py [blob.h [out.bin]]
# Then e.g.:
#   r2 -a 8051 -m 0x1000 out.bin        (radare2; 'pd 20 @ 0x1400')
#   d52 -b -o 0x1000 out.bin            (d52 8051 disassembler)
#   Ghidra: import as raw binary, language 8051:BE:16:default, base 0x1000

import re
import sys

blob = sys.argv[1] if len(sys.argv) > 1 else '../blob.h'
out = sys.argv[2] if len(sys.argv) > 2 else 'avf-code.bin'

src = open(blob).read()
img = bytearray(b'\xff' * 0x2000)
written = [False] * len(img)
writes = []

for m in re.finditer(r'\.bus = 0x01, \.addr = 0x41, 1, (\d+), \{ ([^}]*) \}',
                     src):
    b = [int(x, 16) for x in m.group(2).split(',')]
    if len(b) < 4:
        continue        # address-only writes (reads)
    reg = b[0] << 8 | b[1]
    if not 0x8000 <= reg < 0x9000:
        continue
    words = len(b) // 2 - 1
    writes.append((reg, words))
    for i in range(words):
        a = (reg - 0x8000 + i) * 2
        img[a], img[a + 1] = b[3 + 2 * i], b[2 + 2 * i]
        written[a] = written[a + 1] = True

open(out, 'wb').write(img)

# print contiguous segments (byte addresses) and the lone words
segs = []
for reg, words in writes:
    a, e = (reg - 0x8000) * 2, (reg - 0x8000 + words) * 2
    if segs and segs[-1][1] == a:
        segs[-1][1] = e
    else:
        segs.append([a, e])
BASE = 0x1000
print(f'{out}: {sum(written)} bytes in {len(segs)} pieces, starting at '
      f'0x{BASE:04x} (unwritten bytes are 0xff):')
for a, e in segs:
    print(f'  0x{BASE + a:04x}-0x{BASE + e - 1:04x} ({e - a} bytes)'
          + ('  ' + img[a:e].hex(' ') if e - a <= 8 else ''))
print(f'entry (0x{BASE:04x}): {img[0:3].hex(" ")}')
