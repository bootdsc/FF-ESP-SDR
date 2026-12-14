"""The P4 bridge over WinUSB, through ctypes. Windows binds WinUSB from the
device's MS OS 2.0 descriptor, so nothing is installed; setupapi.dll and
winusb.dll ship with Windows. Opened by interface GUID, never by a path a user
typed. Reads stay queued (several overlapped transfers) so the bus never idles.
"""

from __future__ import annotations

import ctypes
import struct
import sys
from ctypes import wintypes

from . import proto

if sys.platform != "win32":
    raise ImportError("usb_link is Windows only")

_setupapi = ctypes.WinDLL("setupapi", use_last_error=True)
_winusb = ctypes.WinDLL("winusb", use_last_error=True)
_k32 = ctypes.WinDLL("kernel32", use_last_error=True)

PIPE_IN = 0x81
DIGCF_PRESENT = 0x02
DIGCF_DEVICEINTERFACE = 0x10
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
FILE_SHARE_RW = 0x3
OPEN_EXISTING = 3
FILE_ATTRIBUTE_NORMAL = 0x80
FILE_FLAG_OVERLAPPED = 0x40000000
ERROR_IO_PENDING = 997
WAIT_OBJECT_0 = 0
RAW_IO = 0x07
MAXIMUM_TRANSFER_SIZE = 0x08
INVALID_HANDLE = wintypes.HANDLE(-1).value


class GUID(ctypes.Structure):
    _fields_ = [("Data1", wintypes.DWORD), ("Data2", wintypes.WORD),
                ("Data3", wintypes.WORD), ("Data4", ctypes.c_ubyte * 8)]

    @classmethod
    def parse(cls, s: str) -> "GUID":
        h = s.strip("{}").replace("-", "")
        b = bytes.fromhex(h[16:])
        return cls(int(h[0:8], 16), int(h[8:12], 16), int(h[12:16], 16), (ctypes.c_ubyte * 8)(*b))


class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [("cbSize", wintypes.DWORD), ("InterfaceClassGuid", GUID),
                ("Flags", wintypes.DWORD), ("Reserved", ctypes.c_size_t)]


class OVERLAPPED(ctypes.Structure):
    _fields_ = [("Internal", ctypes.c_size_t), ("InternalHigh", ctypes.c_size_t),
                ("Offset", wintypes.DWORD), ("OffsetHigh", wintypes.DWORD),
                ("hEvent", wintypes.HANDLE)]


class SETUP(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("RequestType", ctypes.c_ubyte), ("Request", ctypes.c_ubyte),
                ("Value", ctypes.c_ushort), ("Index", ctypes.c_ushort), ("Length", ctypes.c_ushort)]


_setupapi.SetupDiGetClassDevsW.restype = wintypes.HANDLE
_setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
_setupapi.SetupDiEnumDeviceInterfaces.argtypes = [wintypes.HANDLE, ctypes.c_void_p, ctypes.POINTER(GUID),
                                                  wintypes.DWORD, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA)]
_setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [wintypes.HANDLE, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA),
                                                       ctypes.c_void_p, wintypes.DWORD,
                                                       ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
_setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wintypes.HANDLE]
_k32.CreateFileW.restype = wintypes.HANDLE
_k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
                             wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
_k32.CreateEventW.restype = wintypes.HANDLE
_k32.CreateEventW.argtypes = [ctypes.c_void_p, wintypes.BOOL, wintypes.BOOL, wintypes.LPCWSTR]
_k32.WaitForSingleObject.argtypes = [wintypes.HANDLE, wintypes.DWORD]
_k32.WaitForSingleObject.restype = wintypes.DWORD
_k32.CloseHandle.argtypes = [wintypes.HANDLE]
_k32.ResetEvent.argtypes = [wintypes.HANDLE]
_winusb.WinUsb_Initialize.argtypes = [wintypes.HANDLE, ctypes.POINTER(ctypes.c_void_p)]
_winusb.WinUsb_Free.argtypes = [ctypes.c_void_p]
_winusb.WinUsb_ReadPipe.argtypes = [ctypes.c_void_p, ctypes.c_ubyte, ctypes.c_void_p, wintypes.ULONG,
                                    ctypes.POINTER(wintypes.ULONG), ctypes.POINTER(OVERLAPPED)]
_winusb.WinUsb_GetOverlappedResult.argtypes = [ctypes.c_void_p, ctypes.POINTER(OVERLAPPED),
                                               ctypes.POINTER(wintypes.DWORD), wintypes.BOOL]
_winusb.WinUsb_ControlTransfer.argtypes = [ctypes.c_void_p, SETUP, ctypes.c_void_p, wintypes.ULONG,
                                           ctypes.POINTER(wintypes.ULONG), ctypes.c_void_p]
_winusb.WinUsb_SetPipePolicy.argtypes = [ctypes.c_void_p, ctypes.c_ubyte, wintypes.ULONG, wintypes.ULONG, ctypes.c_void_p]
_winusb.WinUsb_GetPipePolicy.argtypes = [ctypes.c_void_p, ctypes.c_ubyte, wintypes.ULONG,
                                         ctypes.POINTER(wintypes.ULONG), ctypes.c_void_p]
_winusb.WinUsb_AbortPipe.argtypes = [ctypes.c_void_p, ctypes.c_ubyte]


class LinkError(Exception):
    pass


def _err(what: str) -> LinkError:
    return LinkError(f"{what} failed, Windows error {ctypes.get_last_error()}")


def find_paths(guid: str = proto.INTERFACE_GUID) -> list[str]:
    g = GUID.parse(guid)
    h = _setupapi.SetupDiGetClassDevsW(ctypes.byref(g), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE)
    if h == INVALID_HANDLE:
        return []
    paths = []
    try:
        i = 0
        while True:
            d = SP_DEVICE_INTERFACE_DATA()
            d.cbSize = ctypes.sizeof(d)
            if not _setupapi.SetupDiEnumDeviceInterfaces(h, None, ctypes.byref(g), i, ctypes.byref(d)):
                break
            need = wintypes.DWORD()
            _setupapi.SetupDiGetDeviceInterfaceDetailW(h, ctypes.byref(d), None, 0, ctypes.byref(need), None)
            buf = ctypes.create_string_buffer(need.value)
            ctypes.c_uint32.from_buffer(buf).value = 8 if ctypes.sizeof(ctypes.c_void_p) == 8 else 6
            if _setupapi.SetupDiGetDeviceInterfaceDetailW(h, ctypes.byref(d), buf, need, None, None):
                paths.append(ctypes.wstring_at(ctypes.addressof(buf) + 4))
            i += 1
    finally:
        _setupapi.SetupDiDestroyDeviceInfoList(h)
    return paths


class Bridge:
    """One open bridge. read() returns whole blocks' worth of bytes."""

    def __init__(self, path: str | None = None, queued: int = 8, read_bytes: int = 8 * proto.BLOCK_BYTES):
        paths = [path] if path else find_paths()
        if not paths:
            raise LinkError("no bridge found")
        self._file = _k32.CreateFileW(paths[0], GENERIC_READ | GENERIC_WRITE, FILE_SHARE_RW, None,
                                      OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED, None)
        if self._file in (None, INVALID_HANDLE):
            raise _err("opening the bridge")
        self._usb = ctypes.c_void_p()
        if not _winusb.WinUsb_Initialize(self._file, ctypes.byref(self._usb)):
            e = _err("WinUsb_Initialize")
            _k32.CloseHandle(self._file)
            raise e
        self._size = read_bytes
        self._raw_io()
        self._slots = []
        for _ in range(queued):
            ov = OVERLAPPED()
            ov.hEvent = _k32.CreateEventW(None, True, False, None)
            self._slots.append((ctypes.create_string_buffer(self._size), ov))
        self._next = 0
        self._started = False
        self._carry = b""

    def _raw_io(self) -> None:
        mx = wintypes.ULONG()
        ln = wintypes.ULONG(4)
        if _winusb.WinUsb_GetPipePolicy(self._usb, PIPE_IN, MAXIMUM_TRANSFER_SIZE, ctypes.byref(ln), ctypes.byref(mx)):
            if mx.value and self._size > mx.value:
                self._size = mx.value // proto.BLOCK_BYTES * proto.BLOCK_BYTES or proto.BLOCK_BYTES
        on = ctypes.c_ubyte(1)
        _winusb.WinUsb_SetPipePolicy(self._usb, PIPE_IN, RAW_IO, 1, ctypes.byref(on))

    def _submit(self, i: int) -> None:
        buf, ov = self._slots[i]
        _k32.ResetEvent(ov.hEvent)
        if not _winusb.WinUsb_ReadPipe(self._usb, PIPE_IN, buf, self._size, None, ctypes.byref(ov)):
            if ctypes.get_last_error() != ERROR_IO_PENDING:
                raise _err("WinUsb_ReadPipe")

    def read(self, timeout_ms: int = 250) -> bytes | None:
        """Whole 64 KiB blocks, aligned on their headers, or None if nothing came.

        A previous program closing partway through one of the P4's 64 KiB
        transfers leaves the rest of it queued, and every later block offset by
        that much. So the stream is re-aligned on the block magic at a USB packet
        boundary (512 bytes), and any remainder carried to the next call."""
        raw = self._read_raw(timeout_ms)
        if raw is None:
            return None
        buf = self._carry + raw
        if not self._aligned(buf, 0):
            for off in range(512, len(buf) - proto.HEADER_BYTES, 512):
                if self._aligned(buf, off):
                    buf = buf[off:]
                    break
            else:
                self._carry = buf[-proto.BLOCK_BYTES:]
                return None
        whole = len(buf) // proto.BLOCK_BYTES * proto.BLOCK_BYTES
        self._carry = buf[whole:]
        return buf[:whole] or None

    @staticmethod
    def _aligned(buf: bytes, off: int) -> bool:
        return (len(buf) >= off + proto.HEADER_BYTES and
                int.from_bytes(buf[off:off + 4], "little") == proto.MAGIC and
                int.from_bytes(buf[off + 4:off + 6], "little") == proto.VERSION)

    def _read_raw(self, timeout_ms: int) -> bytes | None:
        """Next completed transfer, or None if nothing arrived in time."""
        if not self._started:
            for i in range(len(self._slots)):
                self._submit(i)
            self._started = True
        buf, ov = self._slots[self._next]
        if _k32.WaitForSingleObject(ov.hEvent, timeout_ms) != WAIT_OBJECT_0:
            return None
        n = wintypes.DWORD()
        if not _winusb.WinUsb_GetOverlappedResult(self._usb, ctypes.byref(ov), ctypes.byref(n), False):
            raise _err("reading the bridge")
        data = buf.raw[: n.value]
        self._submit(self._next)
        self._next = (self._next + 1) % len(self._slots)
        return data

    def control_in(self, request: int, length: int, value: int = 0, index: int = 0) -> bytes:
        buf = ctypes.create_string_buffer(length)
        got = wintypes.ULONG()
        if not _winusb.WinUsb_ControlTransfer(self._usb, SETUP(0xC0, request, value, index, length),
                                              buf, length, ctypes.byref(got), None):
            raise _err("control request")
        return buf.raw[: got.value]

    def control_out(self, request: int, value: int = 0, index: int = 0, data: bytes = b"") -> None:
        got = wintypes.ULONG()
        buf = ctypes.create_string_buffer(data, len(data)) if data else None
        if not _winusb.WinUsb_ControlTransfer(self._usb, SETUP(0x40, request, value, index, len(data)),
                                              buf, len(data), ctypes.byref(got), None):
            raise _err("control request")

    def c5_command(self, line: str) -> None:
        """One command line to the C5 (S, V, F <MHz>, O <kHz>, G <index>, W <20|40>)."""
        raw = line.strip().encode("ascii")
        if not 0 < len(raw) < 48:
            raise LinkError("C5 command must be 1 to 47 characters")
        self.control_out(proto.REQ_C5_CMD, data=raw)

    # ---- runtime parameters ----

    def set_param(self, pid: int, value: int) -> None:
        self.control_out(proto.REQ_SET_PARAM, data=struct.pack("<HHi", pid, 0, value))

    def get_param(self, pid: int) -> int:
        return struct.unpack("<i", self.control_in(proto.REQ_GET_PARAM, 4, value=pid))[0]

    # ---- P4 firmware update over this link ----

    def p4_update(self, image: bytes, progress=None) -> None:
        self.control_out(proto.REQ_OTA_BEGIN, data=struct.pack("<I", len(image)))
        for off in range(0, len(image), proto.CHUNK):
            self.control_out(proto.REQ_OTA_DATA, data=image[off:off + proto.CHUNK])
            if progress:
                progress(min(off + proto.CHUNK, len(image)), len(image))
        self.control_out(proto.REQ_OTA_END)

    # ---- C5 flash relay ----

    def c5_flash_mode(self, on: bool) -> None:
        self.control_out(proto.REQ_C5_FLASH, 1 if on else 0)

    def uart_tx(self, data: bytes) -> None:
        for off in range(0, len(data), proto.CHUNK):
            self.control_out(proto.REQ_UART_TX, data=data[off:off + proto.CHUNK])

    def uart_rx(self, max_bytes: int = proto.CHUNK) -> bytes:
        return self.control_in(proto.REQ_UART_RX, max_bytes)

    def uart_baud(self, baud: int) -> None:
        self.control_out(proto.REQ_UART_BAUD, baud // 100)

    def set_mode(self, mode: int) -> None:
        self.control_out(proto.REQ_SET_MODE, mode)

    def set_power(self, on: bool) -> None:
        """C5 on or off; also renews the lease."""
        self.control_out(proto.REQ_SET_POWER, 1 if on else 0)

    def status(self) -> proto.Status | None:
        return proto.parse_status(self.control_in(proto.REQ_GET_STATUS, proto.STATUS_BYTES))

    def close(self) -> None:
        if not self._usb:
            return
        _winusb.WinUsb_AbortPipe(self._usb, PIPE_IN)
        for _, ov in self._slots:
            if self._started:           # wait out the aborted reads before freeing buffers
                n = wintypes.DWORD()
                _winusb.WinUsb_GetOverlappedResult(self._usb, ctypes.byref(ov), ctypes.byref(n), True)
            _k32.CloseHandle(ov.hEvent)
        _winusb.WinUsb_Free(self._usb)
        _k32.CloseHandle(self._file)
        self._usb = ctypes.c_void_p()
