#!/usr/bin/env python3
"""
tzmcfg.py -- View or patch the CfgAnchor multi-lens table in a compiled TZM-02 .bin image.

Usage:
  python tools/tzmcfg.py build/tzm02_release.bin
  python tools/tzmcfg.py build/tzm02_release.bin --slot 0 --focal 58.0 --fstop 2.0 --name "Helios-44 58mm f/2"
  python tools/tzmcfg.py build/tzm02_release.bin --default 0
"""

import argparse
import struct
import sys

MAGIC = b"CfgAnchor\x00"
HEADER_FMT = "<10sBB"
ENTRY_FMT = "<HH64s"
N_SLOTS = 8
ENTRY_SIZE = struct.calcsize(ENTRY_FMT)
HEADER_SIZE = struct.calcsize(HEADER_FMT)
STRUCT_SIZE = HEADER_SIZE + N_SLOTS * ENTRY_SIZE


def fstop_to_bcd(val_str):
    f = float(val_str)
    tenths = int(round(f * 10.0))
    if tenths < 10 or tenths > 99:
        raise ValueError(f"f-stop {val_str} out of BCD 1.0..9.9 range")
    return ((tenths // 10) << 4) | (tenths % 10)


def bcd_to_fstop(bcd):
    return ((bcd >> 4) * 10 + (bcd & 0x0F)) / 10.0


def find_anchor(buf):
    off = buf.find(MAGIC)
    if off < 0:
        raise ValueError("CfgAnchor magic not found in binary")
    if buf.find(MAGIC, off + 1) >= 0:
        raise ValueError("Multiple CfgAnchor blocks found in binary")
    if off + STRUCT_SIZE > len(buf):
        raise ValueError("Truncated CfgAnchor block")
    return off


def show_cfg(buf, off):
    magic, hw_ver, def_idx = struct.unpack_from(HEADER_FMT, buf, off)
    print(f"CfgAnchor @ 0x{off:05X} (hw_version={hw_ver}, default_slot={def_idx})")
    for i in range(N_SLOTS):
        eoff = off + HEADER_SIZE + i * ENTRY_SIZE
        focal10, bcd, raw_name = struct.unpack_from(ENTRY_FMT, buf, eoff)
        name = raw_name.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
        mark = "*" if i == def_idx else " "
        if focal10 == 0:
            print(f" {mark}[{i}] <empty>")
        else:
            print(f" {mark}[{i}] {focal10 / 10.0:6.1f} mm  f/{bcd_to_fstop(bcd):.1f} (0x{bcd:02X})  \"{name}\"")


def main():
    p = argparse.ArgumentParser(description="Inspect/patch TZM-02 CfgAnchor lens preset table")
    p.add_argument("bin_path", help="Path to firmware .bin file")
    p.add_argument("--slot", type=int, choices=range(N_SLOTS), help="Slot index 0..7 to edit")
    p.add_argument("--focal", type=float, help="Focal length in mm (e.g. 58 or 35.0; 0 clears slot)")
    p.add_argument("--fstop", help="Maximum aperture f-number (e.g. 2.0 or 1.4)")
    p.add_argument("--name", help="Lens EXIF name string (max 63 UTF-8 bytes)")
    p.add_argument("--default", type=int, choices=range(N_SLOTS), help="Default boot slot 0..7")
    p.add_argument("-o", "--output", help="Write patched binary to another path (default: in-place)")
    args = p.parse_args()

    with open(args.bin_path, "rb") as f:
        buf = bytearray(f.read())

    off = find_anchor(buf)
    changed = False

    if args.default is not None:
        buf[off + 11] = args.default & 0xFF
        changed = True

    if args.slot is not None:
        eoff = off + HEADER_SIZE + args.slot * ENTRY_SIZE
        cur_f10, cur_bcd, cur_raw = struct.unpack_from(ENTRY_FMT, buf, eoff)
        if args.focal is not None:
            cur_f10 = int(round(args.focal * 10.0))
            if cur_f10 < 0 or cur_f10 > 65535:
                raise ValueError("focal length out of range")
        if args.fstop is not None:
            cur_bcd = fstop_to_bcd(args.fstop)
        if args.name is not None:
            nb = args.name.encode("utf-8")[:63]
            cur_raw = nb + b"\x00" * (64 - len(nb))
        struct.pack_into(ENTRY_FMT, buf, eoff, cur_f10, cur_bcd, cur_raw)
        changed = True

    if changed:
        out_path = args.output or args.bin_path
        with open(out_path, "wb") as f:
            f.write(buf)
        print(f"Updated {out_path}")

    show_cfg(buf, off)


if __name__ == "__main__":
    main()
