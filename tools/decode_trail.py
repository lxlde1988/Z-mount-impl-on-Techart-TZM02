#!/usr/bin/env python3
"""
decode_trail.py -- Decode TZM-02 debug Flash trace dump (0x16000..0x180FF, 0x2100 bytes).

Usage:
  python tools/tzmflash.py --dump 0x16000:0x2100 -o trace.bin
  python tools/decode_trail.py trace.bin
"""

import argparse
import struct

DIAG_MAGIC = 0x545A4D32
DIAG_SLOTS = 4
SLOT_SIZE = 0x800
PAGE_SIZE = 64
PAGES_PER_SLOT = SLOT_SIZE // PAGE_SIZE
TALLY_OFF = DIAG_SLOTS * SLOT_SIZE
TALLY_STAMP = 0x54000000

OUTCOMES = ["OK", "STALL", "TIMEOUT", "RUNAWAY", "WRONG_WAY", "ABORTED"]
MARKS = {0x01: "BOOT", 0x02: "SPI", 0x03: "FOCUS", 0x04: "HOME", 0x05: "OFF", 0x0E: "ERR"}
STATES = {0x04: "IDLE", 0x0E: "HANDSH", 0x10: "AF", 0x12: "MF"}


def fourcc(val):
    return bytes(((val >> 24) & 0xFF, (val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF)).decode(
        "ascii", errors="replace"
    )


def decode_tally(buf):
    if len(buf) < TALLY_OFF + 256:
        print("(no tally page present)")
        return
    words = struct.unpack_from("<64I", buf, TALLY_OFF)
    print(f"=== Boot Tally (stamp=0x{words[0]:08X}) ===")
    if (words[0] & 0xFF000000) != TALLY_STAMP:
        print("  empty / uninitialized tally row")
        return
    print(f"  build_id=0x{words[0] & 0xFFFFFF:06X}")
    for i, w in enumerate(words[1:], 1):
        if w == 0xFFFFFFFF:
            break
        code = (w >> 24) & 0xFF
        boot = (w >> 8) & 0xFF
        data = w & 0xFF
        print(f"  [{i:02d}] {MARKS.get(code, f'0x{code:02X}'):6s} boot={boot:2d} data=0x{data:02X}")


def format_port_in(pin):
    bits = [
        (2, "HREQ"),
        (3, "BUSY"),
        (4, "S0_DI"),
        (5, "S0_SS"),
        (6, "S0_DO"),
        (7, "S0_SCK"),
        (16, "PWR"),
        (22, "LED"),
        (23, "USB"),
        (30, "S1_DI"),
    ]
    return " ".join(f"{name}={(pin >> b) & 1}" for b, name in bits)


def decode_slot(buf, slot_idx):
    base = slot_idx * SLOT_SIZE
    print(f"\n=== Slot {slot_idx} (0x{0x16000 + base:05X}) ===")
    any_rec = False
    for p in range(PAGES_PER_SLOT):
        poff = base + p * PAGE_SIZE
        w = struct.unpack_from("<16I", buf, poff)
        if w[0] != DIAG_MAGIC:
            continue
        any_rec = True
        tag = fourcc(w[2])
        boot_flash = (w[3] >> 16) & 0xFFFF
        boot_noinit = w[3] & 0xFFFF
        prefix = f"  p{p:02d} [{tag}] boot={boot_flash}/{boot_noinit}"
        if tag == "BOOT":
            enc_zero = (w[4] >> 16) & 0xFFFF
            raw_boot = w[4] & 0xFFFF
            lens_idx = (w[5] >> 16) & 0xFFFF
            focal10 = w[5] & 0xFFFF
            print(f"{prefix} enc_zero={enc_zero} raw={raw_boot} lens={lens_idx} ({focal10 / 10.0:.1f}mm)")
        elif tag == "ZDAT":
            s0_status = (w[7] >> 24) & 0xFF
            s0_int = (w[7] >> 16) & 0xFF
            state = (w[7] >> 8) & 0xFF
            av = w[7] & 0xFF
            print(
                f"{prefix} rx={w[4]} moves={w[5]} last_cmd=0x{w[6]:08X} "
                f"state={STATES.get(state, f'0x{state:02X}')} av=0x{av:02X} "
                f"s0_int=0x{s0_int:02X} s0_st=0x{s0_status:02X}"
            )
            if w[8] != 0xFFFFFFFF:
                dma_err = (w[14] >> 16) & 0xFFFF
                unm_cnt = w[14] & 0xFFFF
                print(
                    f"      ctrlb=0x{w[8]:08X} dma_rx={w[10]} dma_tx={w[11]} "
                    f"dma_err={dma_err} spi1={w[12]} unm={unm_cnt} (0x{w[13]:08X})"
                )
                print(f"      PORT_IN=0x{w[9]:08X} [{format_port_in(w[9])}]")
        elif tag == "ZLOG":
            seq_base = w[1] & 0xFF
            cnt = (w[1] >> 8) & 0xFF
            print(f"{prefix} seq={seq_base}..{seq_base + cnt - 1}")
            for i in range(min(cnt, 3)):
                b = 4 + i * 4
                ms = (w[b] >> 16) & 0xFFFF
                st = (w[b] >> 8) & 0xFF
                tx_len = w[b] & 0xFF
                rx_b = struct.pack("<II", w[b + 1], w[b + 2]).hex(" ")
                tx_b = struct.pack("<I", w[b + 3]).hex(" ")
                print(
                    f"      #{seq_base + i:02d} @{ms:5d}ms st={STATES.get(st, f'0x{st:02X}'):6s} "
                    f"rx=[{rx_b}] -> tx[{tx_len:3d}]=[{tx_b}...]"
                )
        elif tag == "FOCS":
            start, target, end = struct.unpack("<3i", struct.pack("<3I", w[4], w[5], w[6]))
            outcome = (w[7] >> 24) & 0xFF
            retargets = (w[7] >> 16) & 0xFF
            ms = w[7] & 0xFFFF
            duty_peak = (w[8] >> 16) & 0xFFFF
            duty_first = w[8] & 0xFFFF
            overshoot = struct.unpack("<i", struct.pack("<I", w[9]))[0]
            oname = OUTCOMES[outcome] if outcome < len(OUTCOMES) else f"0x{outcome:02X}"
            trace = []
            for tw in w[10:16]:
                trace.append(tw & 0xFFFF)
                trace.append((tw >> 16) & 0xFFFF)
            print(
                f"{prefix} {start}->{target} end={end} ({oname}) ms={ms} "
                f"over={overshoot} rt={retargets} duty={duty_first}/{duty_peak} trace={trace[:8]}..."
            )
        else:
            print(f"{prefix} raw=[{w[4]:08X}, {w[5]:08X}, {w[6]:08X}, {w[7]:08X}]")
    if not any_rec:
        print("  <empty>")


def main():
    p = argparse.ArgumentParser(description="Decode TZM-02 Flash debug trail dump")
    p.add_argument("dump_bin", help="Binary file dumped from 0x16000 (0x2100 bytes)")
    args = p.parse_args()

    with open(args.dump_bin, "rb") as f:
        buf = f.read()

    decode_tally(buf)
    for s in range(DIAG_SLOTS):
        decode_slot(buf, s)


if __name__ == "__main__":
    main()
