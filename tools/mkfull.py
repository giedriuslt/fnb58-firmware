#!/usr/bin/env python3
"""Build the one-time install image: bootloader + app + trailer.

Layout written (exactly 1 MiB, 0xFF = erased-flash state elsewhere):

  0x00000  bootloader (already padded to 16 KiB by make-bin.sh)
  0x04000  application (linked at 0x08004000)
  0xFF800  trailer: magic 'FNB5', size, CRC-32(app), ~CRC

The trailer is the bootloader's boot gate: without it (an erased sector)
the device refuses to jump and waits in update mode FOREVER — even right
after a DFU install of a perfectly good app. So the install image embeds
the same four words the bootloader's COMMIT would write, computed from
this build's app binary. The gate stays real: the trailer only matches
when the bytes at 0x08004000 in flash are exactly the app this image
carries; any CDC upload without a fresh COMMIT makes them disagree and
the bootloader falls back to update mode.
"""

import struct
import sys
import zlib

BL_SIZE = 0x4000      # bl9: 16 KiB (bl8 and older: 0x10000)
APP_LIMIT = 0xFF800 - BL_SIZE

round_tag = sys.argv[1]
bl = open(f"fnb58-bl-{round_tag}.bin", "rb").read()
app = open(f"fnb58-app-{round_tag}.bin", "rb").read()

if len(bl) != BL_SIZE:
    sys.exit(f"FATAL: bootloader is {len(bl)} bytes, must be padded to exactly {BL_SIZE:#x}")
if len(app) == 0 or len(app) > APP_LIMIT:
    sys.exit(f"FATAL: app size {len(app)} out of range (0 < size <= {APP_LIMIT:#x})")
# The app must be linked for this layout: cortex-m-rt places Reset first
# in .text, right after the vector table, so the reset vector sits within
# the first 4 KiB past 0x08000000 + BL_SIZE (an "inside the image" range
# check would let a 0x08010000-linked app through).
pc = struct.unpack_from("<I", app, 4)[0] & ~1
if not 0x08000000 + BL_SIZE <= pc < 0x08000000 + BL_SIZE + 0x1000:
    sys.exit(f"FATAL: app reset vector {pc:#010x} is not inside the image at "
             f"{0x08000000 + BL_SIZE:#010x} - linked for another layout?")

size = len(app)
crc = zlib.crc32(app) & 0xFFFFFFFF
trailer = struct.pack(
    "<IIII", int.from_bytes(b"FNB5", "little"), size, crc, crc ^ 0xFFFFFFFF
)

image = bytearray(b"\xff" * 0x100000)
image[0 : len(bl)] = bl
image[BL_SIZE : BL_SIZE + len(app)] = app
image[0xFF800 : 0xFF800 + len(trailer)] = trailer

out = f"fnb58-full-{round_tag}.bin"
open(out, "wb").write(bytes(image))
print(f"trailer: size={size} crc={crc:08X}")
print(f"{out}: 0x100000 bytes")
