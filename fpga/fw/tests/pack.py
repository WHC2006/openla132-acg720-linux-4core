#!/usr/bin/env python3
"""Pack a bare-metal test flat binary (linked at 0x00200000) into a BootROM
image (loaded at 0x00200000) with secondary_entry=0x00200000."""
import struct
import sys

LOAD_ADDR = 0x00200000
ENTRY = 0x00200000
SECONDARY = 0x00200000


def main():
    flat_path, bin_path, img_path = sys.argv[1:4]
    flat = open(flat_path, 'rb').read()
    if len(flat) > ENTRY - LOAD_ADDR + 0x100000:
        raise SystemExit("flat binary too large")
    pad = ENTRY - LOAD_ADDR
    payload = b'\x00' * pad + flat
    # BootROM loads at LOAD_ADDR and jumps to ENTRY; binary offset 0 maps to
    # LOAD_ADDR. Matching Linux layout expectation, code lands at ENTRY.
    open(bin_path, 'wb').write(payload)
    csum = sum(payload) & 0xffffffff
    hdr = bytearray(512)
    hdr[0:8] = b'LA32IMG\x00'
    struct.pack_into('<I', hdr, 8, len(payload))
    struct.pack_into('<I', hdr, 12, csum)
    struct.pack_into('<I', hdr, 16, LOAD_ADDR)
    struct.pack_into('<I', hdr, 20, ENTRY)
    struct.pack_into('<I', hdr, 24, SECONDARY)
    img = bytes(hdr) + payload
    open(img_path, 'wb').write(img)
    print(f"flat={len(flat)} payload={len(payload)} img={len(img)} "
          f"sum=0x{csum:08x}")


if __name__ == '__main__':
    main()
