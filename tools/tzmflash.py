#!/usr/bin/env python3
"""
tzmflash.py -- Windows HID flasher and flash dumper for TECHART TZM-02 (and compatible SAM D21 adapters).

Protocol (64-byte HID payload, prefixed with report ID 0x00 on Windows):
  magic = 95 27 68 18
  CHECK: 95 27 68 18 02 02              -> returns 95 27 68 18 02 02 <ver[0..2]> ...
  START: 95 27 68 18 01 01 <ver[0..2]>  -> arms sequential write at 0x5000
  DATA:  <64 raw bytes>                 -> writes chunk, replies ACK report
  READ:  95 27 68 18 03 03 <u32 addr>   -> returns 64 raw flash bytes at addr
"""

import argparse
import ctypes
from ctypes import wintypes
import struct
import sys

MAGIC = bytes((0x95, 0x27, 0x68, 0x18))
CMD_START = bytes((0x01, 0x01))
CMD_CHECK = bytes((0x02, 0x02))
CMD_READ = bytes((0x03, 0x03))

PAYLOAD_LEN = 64
DEFAULT_VID = 0x0483
DEFAULT_PID = 0x5710

_setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
_hid = ctypes.WinDLL("hid", use_last_error=True)
_kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)


class _GUID(ctypes.Structure):
    _fields_ = [
        ("Data1", wintypes.DWORD),
        ("Data2", wintypes.WORD),
        ("Data3", wintypes.WORD),
        ("Data4", ctypes.c_ubyte * 8),
    ]


class _SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [
        ("cbSize", wintypes.DWORD),
        ("InterfaceClassGuid", _GUID),
        ("Flags", wintypes.DWORD),
        ("Reserved", ctypes.POINTER(ctypes.c_ulong)),
    ]


class _HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [
        ("Size", wintypes.ULONG),
        ("VendorID", wintypes.USHORT),
        ("ProductID", wintypes.USHORT),
        ("VersionNumber", wintypes.USHORT),
    ]


class _HIDP_CAPS(ctypes.Structure):
    _fields_ = [
        ("Usage", wintypes.USHORT),
        ("UsagePage", wintypes.USHORT),
        ("InputReportByteLength", wintypes.USHORT),
        ("OutputReportByteLength", wintypes.USHORT),
        ("FeatureReportByteLength", wintypes.USHORT),
        ("Reserved", wintypes.USHORT * 17),
        ("NumberLinkCollectionNodes", wintypes.USHORT),
        ("NumberInputButtonCaps", wintypes.USHORT),
        ("NumberInputValueCaps", wintypes.USHORT),
        ("NumberInputDataIndices", wintypes.USHORT),
        ("NumberOutputButtonCaps", wintypes.USHORT),
        ("NumberOutputValueCaps", wintypes.USHORT),
        ("NumberOutputDataIndices", wintypes.USHORT),
        ("NumberFeatureButtonCaps", wintypes.USHORT),
        ("NumberFeatureValueCaps", wintypes.USHORT),
        ("NumberFeatureDataIndices", wintypes.USHORT),
    ]


class _OVERLAPPED(ctypes.Structure):
    _fields_ = [
        ("Internal", ctypes.c_void_p),
        ("InternalHigh", ctypes.c_void_p),
        ("Offset", wintypes.DWORD),
        ("OffsetHigh", wintypes.DWORD),
        ("hEvent", wintypes.HANDLE),
    ]


_DIGCF_PRESENT = 0x02
_DIGCF_DEVICEINTERFACE = 0x10
_GENERIC_READ = 0x80000000
_GENERIC_WRITE = 0x40000000
_FILE_SHARE_READ = 0x01
_FILE_SHARE_WRITE = 0x02
_OPEN_EXISTING = 3
_FILE_FLAG_OVERLAPPED = 0x40000000
_ERROR_IO_PENDING = 997
_INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value

_setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
_setupapi.SetupDiEnumDeviceInterfaces.argtypes = [
    ctypes.c_void_p,
    ctypes.c_void_p,
    ctypes.POINTER(_GUID),
    wintypes.DWORD,
    ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
]
_setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(_SP_DEVICE_INTERFACE_DATA),
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.c_void_p,
]
_setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
_kernel32.CreateFileW.restype = ctypes.c_void_p
_kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR,
    wintypes.DWORD,
    wintypes.DWORD,
    ctypes.c_void_p,
    wintypes.DWORD,
    wintypes.DWORD,
    ctypes.c_void_p,
]
_kernel32.CreateEventW.restype = ctypes.c_void_p
_kernel32.WriteFile.argtypes = [
    ctypes.c_void_p,
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.POINTER(_OVERLAPPED),
]
_kernel32.ReadFile.argtypes = [
    ctypes.c_void_p,
    ctypes.c_void_p,
    wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD),
    ctypes.POINTER(_OVERLAPPED),
]
_kernel32.WaitForSingleObject.argtypes = [ctypes.c_void_p, wintypes.DWORD]
_kernel32.GetOverlappedResult.argtypes = [
    ctypes.c_void_p,
    ctypes.POINTER(_OVERLAPPED),
    ctypes.POINTER(wintypes.DWORD),
    wintypes.BOOL,
]
_kernel32.CancelIo.argtypes = [ctypes.c_void_p]
_kernel32.CloseHandle.argtypes = [ctypes.c_void_p]
_hid.HidD_GetHidGuid.argtypes = [ctypes.POINTER(_GUID)]
_hid.HidD_GetPreparsedData.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
_hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
_hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(_HIDP_CAPS)]
_hid.HidD_GetAttributes.argtypes = [ctypes.c_void_p, ctypes.POINTER(_HIDD_ATTRIBUTES)]
_hid.HidD_GetProductString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.ULONG]
_hid.HidD_GetManufacturerString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.ULONG]
_hid.HidD_GetSerialNumberString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.ULONG]


def find_hid_paths(vid=DEFAULT_VID, pid=DEFAULT_PID):
    """Return Windows HID device interface paths matching vid and pid."""
    guid = _GUID()
    _hid.HidD_GetHidGuid(ctypes.byref(guid))
    hdev = _setupapi.SetupDiGetClassDevsW(
        ctypes.byref(guid), None, None, _DIGCF_PRESENT | _DIGCF_DEVICEINTERFACE
    )
    if hdev == _INVALID_HANDLE_VALUE:
        raise OSError(ctypes.get_last_error(), "SetupDiGetClassDevsW failed")
    paths = []
    idx = 0
    cb_size = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
    try:
        while True:
            iface = _SP_DEVICE_INTERFACE_DATA()
            iface.cbSize = ctypes.sizeof(iface)
            if not _setupapi.SetupDiEnumDeviceInterfaces(
                hdev, None, ctypes.byref(guid), idx, ctypes.byref(iface)
            ):
                break
            req = wintypes.DWORD(0)
            _setupapi.SetupDiGetDeviceInterfaceDetailW(
                hdev, ctypes.byref(iface), None, 0, ctypes.byref(req), None
            )
            buf = ctypes.create_string_buffer(req.value)
            struct.pack_into("<I", buf, 0, cb_size)
            if _setupapi.SetupDiGetDeviceInterfaceDetailW(
                hdev, ctypes.byref(iface), buf, req.value, None, None
            ):
                path = ctypes.wstring_at(ctypes.addressof(buf) + 4)
                low = path.lower()
                if f"vid_{vid:04x}" in low and f"pid_{pid:04x}" in low:
                    paths.append(path)
            idx += 1
    finally:
        _setupapi.SetupDiDestroyDeviceInfoList(hdev)
    return paths


class WinHidAdapter:
    """Windows HID client speaking the TECHART bootloader protocol."""

    def __init__(self, path, timeout_ms=5000):
        self.path = path
        self.timeout_ms = timeout_ms
        self.handle = _kernel32.CreateFileW(
            path,
            _GENERIC_READ | _GENERIC_WRITE,
            _FILE_SHARE_READ | _FILE_SHARE_WRITE,
            None,
            _OPEN_EXISTING,
            _FILE_FLAG_OVERLAPPED,
            None,
        )
        if self.handle == _INVALID_HANDLE_VALUE:
            raise OSError(ctypes.get_last_error(), f"Failed to open {path}")
        self.attrs = _HIDD_ATTRIBUTES(Size=ctypes.sizeof(_HIDD_ATTRIBUTES))
        _hid.HidD_GetAttributes(self.handle, ctypes.byref(self.attrs))
        pp = ctypes.c_void_p()
        if not _hid.HidD_GetPreparsedData(self.handle, ctypes.byref(pp)):
            _kernel32.CloseHandle(self.handle)
            raise OSError("HidD_GetPreparsedData failed")
        try:
            self.caps = _HIDP_CAPS()
            _hid.HidP_GetCaps(pp, ctypes.byref(self.caps))
        finally:
            _hid.HidD_FreePreparsedData(pp)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        if self.handle and self.handle != _INVALID_HANDLE_VALUE:
            _kernel32.CloseHandle(self.handle)
            self.handle = None

    def strings(self):
        sbuf = ctypes.create_unicode_buffer(128)
        mfg = sbuf.value if _hid.HidD_GetManufacturerString(self.handle, sbuf, 256) else "?"
        prod = sbuf.value if _hid.HidD_GetProductString(self.handle, sbuf, 256) else "?"
        ser = sbuf.value if _hid.HidD_GetSerialNumberString(self.handle, sbuf, 256) else "?"
        return mfg, prod, ser

    def _io(self, fn, buf, length):
        ev = _kernel32.CreateEventW(None, True, False, None)
        ov = _OVERLAPPED(hEvent=ev)
        transferred = wintypes.DWORD(0)
        try:
            ok = fn(self.handle, buf, length, ctypes.byref(transferred), ctypes.byref(ov))
            if not ok:
                err = ctypes.get_last_error()
                if err != _ERROR_IO_PENDING:
                    raise OSError(err, "HID I/O failed")
                if _kernel32.WaitForSingleObject(ev, self.timeout_ms) != 0:
                    _kernel32.CancelIo(self.handle)
                    return None
                _kernel32.GetOverlappedResult(
                    self.handle, ctypes.byref(ov), ctypes.byref(transferred), False
                )
            return transferred.value
        finally:
            _kernel32.CloseHandle(ev)

    def send(self, payload):
        if len(payload) > PAYLOAD_LEN:
            raise ValueError("payload exceeds 64 bytes")
        out_len = self.caps.OutputReportByteLength
        buf = (ctypes.c_ubyte * out_len)()
        buf[0] = 0
        for i, b in enumerate(payload):
            if 1 + i < out_len:
                buf[1 + i] = b
        if self._io(_kernel32.WriteFile, buf, out_len) is None:
            raise TimeoutError("HID write timeout")

    def recv(self):
        in_len = self.caps.InputReportByteLength
        buf = (ctypes.c_ubyte * in_len)()
        n = self._io(_kernel32.ReadFile, buf, in_len)
        if n is None:
            return None
        return bytes(buf[1:min(n, 1 + PAYLOAD_LEN)])

    def _expect(self, cmd):
        rep = self.recv()
        if rep is None:
            raise TimeoutError("no reply from device")
        if rep[:4] != MAGIC:
            raise IOError(f"bad magic in reply: {rep[:8].hex(' ')}")
        if rep[4:6] != cmd:
            raise IOError(f"reply for {rep[4:6].hex()}, expected {cmd.hex()}")
        return rep

    def check(self):
        self.send(MAGIC + CMD_CHECK)
        rep = self._expect(CMD_CHECK)
        return rep[6], rep[7], rep[8]

    def start(self, version):
        self.send(MAGIC + CMD_START + bytes(version))
        self._expect(CMD_START)

    def read_at(self, addr):
        self.send(MAGIC + CMD_READ + struct.pack("<I", addr))
        rep = self.recv()
        if rep is None:
            raise TimeoutError(f"no reply to READ at 0x{addr:08x}")
        return rep


def parse_version(s):
    parts = s.split(".")
    if len(parts) != 3:
        raise ValueError("version must be M.m.p, e.g. 1.3.0")
    ver = tuple(int(p, 10) for p in parts)
    if not all(0 <= b <= 255 for b in ver):
        raise ValueError("version component out of 0..255")
    return ver


def validate_app_image(image):
    """Sanity-check ARM Cortex-M0+ vector table linked at 0x5000."""
    if len(image) < 0xB0:
        return "image smaller than SAM D21 vector table"
    sp, reset = struct.unpack_from("<II", image, 0)
    if not (0x20000000 < sp <= 0x20010000):
        return f"suspicious initial SP 0x{sp:08x} (expected 0x2000xxxx)"
    if not (0x5000 < reset < 0x40000) or (reset & 1) == 0:
        return f"suspicious Reset_Handler 0x{reset:08x} (expected odd Thumb addr >= 0x5000)"
    return None


def main():
    ap = argparse.ArgumentParser(description="TECHART TZM-02 Windows HID tool")
    ap.add_argument("firmware", nargs="?", help="path to .bin image to flash")
    ap.add_argument("--vid", type=lambda s: int(s, 16), default=DEFAULT_VID)
    ap.add_argument("--pid", type=lambda s: int(s, 16), default=DEFAULT_PID)
    ap.add_argument("--check", action="store_true", help="query version (read-only)")
    ap.add_argument("--probe", metavar="ADDR", type=lambda s: int(s, 0), help="read 64B at ADDR")
    ap.add_argument("--dump", metavar="ADDR:LEN", help="dump flash range, e.g. 0x0:0x5000")
    ap.add_argument("-o", "--out", help="output file for --dump")
    ap.add_argument("--declare-version", metavar="M.m.p", type=parse_version)
    ap.add_argument("--force", action="store_true", help="skip image vector table check")
    ap.add_argument("-y", "--yes", action="store_true", help="skip flash confirmation")
    args = ap.parse_args()

    paths = find_hid_paths(args.vid, args.pid)
    if not paths:
        sys.exit(f"No HID device found for {args.vid:04x}:{args.pid:04x}.")

    with WinHidAdapter(paths[0]) as dev:
        mfg, prod, ser = dev.strings()
        print(
            f"Connected: {mfg} {prod} (S/N {ser}, "
            f"{dev.attrs.VendorID:04x}:{dev.attrs.ProductID:04x})"
        )

        if args.check:
            print("Bootloader version: %d.%d.%d" % dev.check())
            return

        if args.probe is not None:
            rep = dev.read_at(args.probe)
            for i in range(0, len(rep), 16):
                print(f"  0x{args.probe + i:08x}: {rep[i:i+16].hex(' ')}")
            return

        if args.dump:
            a_str, l_str = args.dump.split(":")
            addr, length = int(a_str, 0), int(l_str, 0)
            out = bytearray()
            while len(out) < length:
                out += dev.read_at(addr + len(out))
                if len(out) % 4096 == 0:
                    print(f"  read {len(out)}/{length} bytes", flush=True)
            data = bytes(out[:length])
            if args.out:
                with open(args.out, "wb") as f:
                    f.write(data)
                print(f"Wrote {length} bytes to {args.out}")
            else:
                print(data.hex(" "))
            return

        if not args.firmware:
            ap.error("specify firmware path or --check / --probe / --dump")

        with open(args.firmware, "rb") as f:
            image = f.read()
        if not args.force:
            err = validate_app_image(image)
            if err:
                sys.exit(f"Refusing to flash: {err} (use --force to override)")

        ver = dev.check()
        print("Device current version: %d.%d.%d" % ver)
        declare = args.declare_version if args.declare_version else ver
        print(f"Image: {args.firmware} ({len(image)} bytes), declaring %d.%d.%d" % declare)

        if not args.yes:
            ans = input("Flash this firmware to 0x5000? [y/N] ")
            if ans.strip().lower() not in ("y", "yes"):
                sys.exit("Aborted.")

        dev.start(declare)
        limit = (len(image) // 1024) * 1024 + 1024
        pos = 0
        sent = 0
        while pos <= limit:
            dev.send(image[pos:pos + PAYLOAD_LEN])
            if dev.recv() is None:
                raise TimeoutError(f"device stopped acking at offset {pos}")
            pos += PAYLOAD_LEN
            sent += 1
            if sent % 32 == 0 or pos > limit:
                pct = min(100, int(100 * pos / limit))
                print(f"\r  {pct:3d}% ({min(pos, limit)}/{limit} bytes)", end="", flush=True)
        print(f"\nDone ({sent} chunks). Unplug USB cable.")


if __name__ == "__main__":
    main()
