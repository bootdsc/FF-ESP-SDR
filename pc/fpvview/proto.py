"""Mirror of p4/main/proto.h. tests/test_proto.py fails if the two drift."""

from __future__ import annotations

import struct
from dataclasses import dataclass

import numpy as np

MAGIC = 0x55563543
VERSION = 2
BLOCK_BYTES = 65024             # one USB transfer: 127 packets of 512
HEADER_BYTES = 56
PAYLOAD_BYTES = BLOCK_BYTES - HEADER_BYTES
STATUS_BYTES = 64
LEVEL_SAMPLE = 64           # raw bytes per capture node behind the header's bus statistics

VID = 0x1209
PID = 0x0001
REQ_SET_MODE = 0x10
REQ_GET_STATUS = 0x11
REQ_SET_POWER = 0x12
REQ_C5_CMD = 0x13
REQ_SET_PARAM = 0x14
REQ_GET_PARAM = 0x15
REQ_OTA_BEGIN = 0x30
REQ_OTA_DATA = 0x31
REQ_OTA_END = 0x32
REQ_C5_FLASH = 0x40
REQ_UART_TX = 0x41
REQ_UART_RX = 0x42
REQ_UART_BAUD = 0x43
CHUNK = 4096

# Runtime parameters on the P4 (RAM only; power-up restores defaults).
PARAMS = {
    "cmd_attach": 0, "cmd_open_drain": 1, "free_run": 2, "free_run_ms": 3, "lease_ms": 4,
    "no_clock_kick_s": 5, "replay_ms": 6, "pulls_when_off": 7, "capture_src": 8, "sample_edge": 9,
    "c5_force": 10, "capture_restart": 11, "pre_release_us": 12,
}
P_COUNT = 13
REQ_MS_OS_20 = 0x20
LEASE_MS = 5000             # the C5 stays on only while the host renews this often
FLAG_GAP = 0x01

MODE_A6, MODE_B8, MODE_C6, MODE_R8, MODE_T, MODE_S10, MODE_S5, MODE_RI8, MODE_LA, MODE_S20 = range(10)
MODE_COUNT = 10
LA_HZ = 160_000_000
MODE_NAMES = {MODE_A6: "A6", MODE_B8: "B8", MODE_C6: "C6", MODE_R8: "R8", MODE_T: "T",
              MODE_S10: "S10", MODE_S5: "S5", MODE_RI8: "RI8", MODE_LA: "LA", MODE_S20: "S20"}
SDR_MODES = (MODE_S20, MODE_S10, MODE_S5, MODE_RI8)
# Raw bus samples per output sample.
MODE_DECIMATION = {MODE_A6: 1, MODE_B8: 2, MODE_C6: 2, MODE_R8: 1, MODE_T: 1,
                   MODE_S10: 4, MODE_S5: 8, MODE_RI8: 1, MODE_LA: 1, MODE_S20: 2}
HALF_RATE_FACTOR = 2        # unpack_half output rate = bus rate / 2, every video mode

INTERFACE_GUID = "{6E0B1F52-9C3A-4D5E-8B71-2A4F9C0D3E17}"

_HEADER = struct.Struct("<IHBBIIIIII" "IIBBHBBBBII")
_STATUS = struct.Struct("<IHBBIIIIII" "HHBBBBIIIIII")
assert _HEADER.size == HEADER_BYTES and _STATUS.size == STATUS_BYTES


@dataclass
class Header:
    magic: int
    version: int
    mode: int
    flags: int
    seq: int
    payload_bytes: int
    samples: int
    drops_rx: int
    drops_usb: int
    rate_hz: int
    t_first_us: int = 0
    t_done_us: int = 0
    level_min: int = 0
    level_max: int = 0
    level_mean_x4: int = 0
    bits_seen: int = 0
    c5_power: int = 0
    backlog: int = 0
    free_blocks: int = 0
    nodes_total: int = 0
    reserved: int = 0

    @property
    def gap(self) -> bool:
        return bool(self.flags & FLAG_GAP)


@dataclass
class Status:
    magic: int
    version: int
    mode: int
    mounted: int
    seq: int
    usb_bytes_per_s: int
    c5_power: int
    drops_rx: int
    drops_usb: int
    rate_hz: int
    pack_busy_permille: int
    nodes_per_s: int
    min_free_blocks: int
    max_backlog: int
    c5_resets: int
    reserved8: int
    max_usb_gap_us: int
    uptime_s: int
    c5_on_s: int
    usb_xfers_per_s: int
    reserved0: int
    reserved1: int


def parse_header(block: bytes | memoryview) -> Header | None:
    h = Header(*_HEADER.unpack_from(block, 0))
    if h.magic != MAGIC or h.version != VERSION or h.mode >= MODE_COUNT:
        return None
    if h.payload_bytes > PAYLOAD_BYTES:
        return None
    return h


def pack_header(h: Header) -> bytes:
    return _HEADER.pack(*(getattr(h, f) for f in Header.__dataclass_fields__))


def parse_status(raw: bytes) -> Status | None:
    if len(raw) < _STATUS.size:
        return None
    s = Status(*_STATUS.unpack_from(raw, 0))
    return s if s.magic == MAGIC else None


def _split6(p: np.ndarray):
    """3 bytes to 4 six bit samples, byte-wide ops only."""
    g = p[: len(p) // 3 * 3].reshape(-1, 3)
    b0, b1, b2 = g[:, 0], g[:, 1], g[:, 2]
    return b0 & 63, (b0 >> 6) | ((b1 & 15) << 2), (b1 >> 4) | ((b2 & 3) << 4), b2 >> 2


def _unpack6(p: np.ndarray) -> np.ndarray:
    s = _split6(p)
    out = np.empty((len(s[0]), 4), np.uint8)
    for i in range(4):
        out[:, i] = s[i]
    return out.reshape(-1)


def unpack_half(mode: int, payload: np.ndarray) -> np.ndarray:
    """Payload to samples at half the bus rate (20 MS/s), 0..63, float32.
    40 MS/s modes are pair averaged here, cheaper than unpacking then averaging."""
    if mode == MODE_A6:
        s0, s1, s2, s3 = _split6(payload)
        out = np.empty((len(s0), 2), np.float32)
        out[:, 0] = s0 + s1
        out[:, 1] = s2 + s3
        out *= 0.5
        return out.reshape(-1)
    if mode == MODE_R8:
        r = payload & 63
        return (r[0::2] + r[1::2]).astype(np.float32) * 0.5
    return unpack_payload(mode, payload)


def unpack_payload(mode: int, payload: np.ndarray) -> np.ndarray:
    """Payload bytes to samples on a 0..63 scale, float32."""
    if mode in (MODE_A6, MODE_C6):
        return _unpack6(payload).astype(np.float32)
    if mode == MODE_B8:
        return payload.astype(np.float32) * 0.25        # pair sum << 1, back to 0..63
    if mode == MODE_R8:
        return (payload & 63).astype(np.float32)
    return payload.astype(np.float32)


_SEXT4 = (np.arange(16) ^ 8) - 8


def unpack_s20_int8(payload: np.ndarray) -> np.ndarray:
    """S20 payload (4 samples of 5+5 bits in 5 bytes) to int8 I, Q interleaved, scaled
    like S10: pair sum -16..14 times 8."""
    g = payload[: len(payload) // 5 * 5].reshape(-1, 5).astype(np.uint64)
    v = g[:, 0] | g[:, 1] << 8 | g[:, 2] << 16 | g[:, 3] << 24 | g[:, 4] << 32
    s = ((v[:, None] >> np.array([0, 10, 20, 30], np.uint64)) & 1023).astype(np.int16).ravel()
    out = np.empty(2 * len(s), np.int8)
    out[0::2] = ((s >> 5) - 16) * 8
    out[1::2] = ((s & 31) - 16) * 8
    return out


def pack_s20(iq: np.ndarray) -> bytes:
    """Complex samples (full scale +-1, length a multiple of 4) to the S20 wire format."""
    i = np.clip(np.round(iq.real * 16), -16, 14).astype(np.int64) + 16
    q = np.clip(np.round(iq.imag * 16), -16, 14).astype(np.int64) + 16
    s = (q | i << 5).reshape(-1, 4)
    v = s[:, 0] | s[:, 1] << 10 | s[:, 2] << 20 | s[:, 3] << 30
    return (v[:, None] >> np.arange(0, 40, 8)).astype(np.uint8).tobytes()


def unpack_iq(mode: int, payload: np.ndarray) -> np.ndarray:
    """SDR payload to complex64, full scale about +-1."""
    if mode == MODE_S20:
        payload = unpack_s20_int8(payload).view(np.uint8)
    if mode == MODE_RI8:
        return (_SEXT4[payload >> 4] + 1j * _SEXT4[payload & 15]).astype(np.complex64) / 8.0
    v = payload[: len(payload) // 2 * 2].view(np.int8).astype(np.float32).reshape(-1, 2)
    return (v[:, 0] + 1j * v[:, 1]).astype(np.complex64) / 128.0


def pack6(samples: np.ndarray) -> bytes:
    """0..63 samples, length a multiple of 4, to the 6 bit wire format."""
    s = samples.astype(np.uint32).reshape(-1, 4) & 63
    w = s[:, 0] | s[:, 1] << 6 | s[:, 2] << 12 | s[:, 3] << 18
    out = np.empty((len(w), 3), np.uint8)
    out[:, 0] = w & 255
    out[:, 1] = (w >> 8) & 255
    out[:, 2] = (w >> 16) & 255
    return out.tobytes()
