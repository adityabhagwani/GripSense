"""Reads the capstone firmware's capture-mode stream (fatigue_sensor, CAPTURE_MODE 1).

Copied down from the team repo's tools/capture_format.py so this demo stands alone.
Frame, little-endian: A5 5A | type u8 | length u16 | payload | crc16 (CCITT-FALSE over type..payload)
  STATUS 0x01: u8 ver, u16 emg_hz, u16 adc_hz, u16 imu_hz, u16 emg_per_mv, u32 emg_index,
               u32 millis, u32 adc_overflows, u32 frames_dropped
  EMG    0x02: u32 first sample index, u8 n, u8 clipped, n x u16 (1/emg_per_mv mV at the ADC pin)
Other frame types (IMU, reps, lifts) are ignored here.
"""
from __future__ import annotations

import struct

import numpy as np

SYNC = b"\xa5\x5a"
STATUS, EMG = 0x01, 0x02
MAX_PAYLOAD = 1024


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(ftype: int, payload: bytes) -> bytes:
    """Builds one frame (used by tests)."""
    body = bytes([ftype]) + struct.pack("<H", len(payload)) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


class FrameReader:
    """Finds frames in a byte stream fed in arbitrary chunks."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.crc_errors = 0
        self.skipped_bytes = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf += data
        out = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                keep = 1 if self.buf.endswith(SYNC[:1]) else 0
                self.skipped_bytes += len(self.buf) - keep
                del self.buf[: len(self.buf) - keep]
                return out
            if start:
                self.skipped_bytes += start
                del self.buf[:start]
            if len(self.buf) < 5:
                return out
            ftype, length = self.buf[2], self.buf[3] | self.buf[4] << 8
            if length > MAX_PAYLOAD:
                self.skipped_bytes += 1
                del self.buf[:1]
                continue
            total = 7 + length
            if len(self.buf) < total:
                return out
            body = bytes(self.buf[2:5 + length])
            crc = self.buf[5 + length] | self.buf[6 + length] << 8
            if crc16(body) != crc:
                self.crc_errors += 1
                self.skipped_bytes += 1
                del self.buf[:1]
                continue
            out.append((ftype, bytes(self.buf[5:5 + length])))
            del self.buf[:total]


class EmgDecoder:
    """Frames -> EMG chunks (first_index, samples_mv, clipped) plus stream health."""

    def __init__(self) -> None:
        self.reader = FrameReader()
        self.emg_hz = 2000
        self.emg_per_mv = 10
        self.adc_overflows = 0
        self.frames_dropped = 0
        self.got_status = False

    def feed(self, data: bytes) -> list[tuple[int, np.ndarray, int]]:
        chunks = []
        for ftype, p in self.reader.feed(data):
            if ftype == STATUS and len(p) >= 25:
                _, emg_hz, _, _, per_mv, _, _, ovf, dropped = struct.unpack_from("<BHHHHIIII", p)
                self.emg_hz, self.emg_per_mv = emg_hz or self.emg_hz, per_mv or self.emg_per_mv
                self.adc_overflows, self.frames_dropped = ovf, dropped
                self.got_status = True
            elif ftype == EMG and len(p) >= 6:
                first, n, clipped = struct.unpack_from("<IBB", p)
                vals = np.frombuffer(p, dtype="<u2", count=n, offset=6).astype(float) / self.emg_per_mv
                chunks.append((first, vals, clipped))
        return chunks
