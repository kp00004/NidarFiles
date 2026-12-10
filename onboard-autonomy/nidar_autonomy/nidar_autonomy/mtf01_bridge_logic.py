"""MTF-01 on the Jetson (pure logic, no ROS): pick the optical-flow and
rangefinder messages out of the sensor's serial MAVLink stream and turn
them into frames MAVROS can pass on to the Pixhawk.

Why: on this drone the Pixhawk's TELEM/GPS ports are not usable, so the
MicoAir MTF-01 is wired to the Jetson's 40-pin header UART (/dev/ttyTHS1)
instead. The Pixhawk still does the sensor fusion: FLOW_TYPE=5 and
RNGFND1_TYPE=10 accept OPTICAL_FLOW / DISTANCE_SENSOR from ANY MAVLink link,
so mtf01_bridge_node forwards them over MAVROS's Ethernet link
(/uas1/mavlink_sink). Only these two message ids are forwarded; the
sensor's own HEARTBEAT is dropped so it never shows up as a vehicle.

The MTF-01 in "Mav_APM" mode may send MAVLink1 or MAVLink2; both are
accepted (CRC-checked) and re-sent as MAVLink2 with the sensor's own
sysid/compid.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Optional

from .telem_command_codec import x25_crc

MSG_ID_OPTICAL_FLOW = 100
MSG_ID_DISTANCE_SENSOR = 132
FORWARD_CRC_EXTRA = {MSG_ID_OPTICAL_FLOW: 175, MSG_ID_DISTANCE_SENSOR: 85}
# Longest payload each can have (with MAVLink2 extension fields)
_MAX_LEN = {MSG_ID_OPTICAL_FLOW: 34, MSG_ID_DISTANCE_SENSOR: 39}

MAVLINK1_MAGIC = 0xFE
MAVLINK2_MAGIC = 0xFD
_V1_HEADER = 6  # magic len seq sys comp msgid
_V2_HEADER = 10  # magic len incompat compat seq sys comp msgid(3)
_V2_SIGNED = 0x01
_V2_SIGNATURE = 13
_MAX_BUFFER = 4096

# OPTICAL_FLOW base layout (MAVLink wire order), 26 bytes:
# time_usec u64, flow_comp_m_x f, flow_comp_m_y f, ground_distance f,
# flow_x i16, flow_y i16, sensor_id u8, quality u8
_FLOW_FMT = "<QfffhhBB"
_FLOW_LEN = struct.calcsize(_FLOW_FMT)
# DISTANCE_SENSOR base layout, 14 bytes: time_boot_ms u32, min u16, max u16,
# current u16 (cm), type u8, id u8, orientation u8, covariance u8
_DIST_FMT = "<IHHHBBBB"
_DIST_LEN = struct.calcsize(_DIST_FMT)


@dataclass(frozen=True)
class SensorFrame:
    msgid: int
    sysid: int
    compid: int
    seq: int
    payload: bytes  # as received (MAVLink2 may be truncated)


class Mtf01Parser:
    """Serial bytes in, CRC-verified OPTICAL_FLOW / DISTANCE_SENSOR frames
    out. Anything else (heartbeats, garbage, bad CRC) is skipped; a bad
    CRC costs one byte and the parser resyncs."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.bad_crc = 0

    def feed(self, data: bytes) -> List[SensorFrame]:
        self._buf.extend(data)
        if len(self._buf) > _MAX_BUFFER:
            del self._buf[: len(self._buf) - _MAX_BUFFER]
        out: List[SensorFrame] = []
        while True:
            start = _find_magic(self._buf)
            if start < 0:
                self._buf.clear()
                return out
            if start:
                del self._buf[:start]
            v1 = self._buf[0] == MAVLINK1_MAGIC
            header_end = _V1_HEADER if v1 else _V2_HEADER
            if len(self._buf) < header_end:
                return out
            length = self._buf[1]
            msgid = self._buf[5] if v1 else int.from_bytes(self._buf[7:10], "little")
            crc_extra = FORWARD_CRC_EXTRA.get(msgid)
            if crc_extra is None or length > _MAX_LEN[msgid] or (not v1 and self._buf[2] & ~_V2_SIGNED):
                # Not a frame we forward (HEARTBEAT etc.), or a false start
                # inside data (impossible length/flags): drop one byte and
                # resync. Decided from the header alone, so a false length
                # byte never makes the parser wait for data that isn't coming.
                del self._buf[:1]
                continue
            total = header_end + length + 2
            if not v1 and self._buf[2] & _V2_SIGNED:
                total += _V2_SIGNATURE
            if len(self._buf) < total:
                return out
            if v1:
                sysid, compid, seq = self._buf[3], self._buf[4], self._buf[2]
            else:
                sysid, compid, seq = self._buf[5], self._buf[6], self._buf[4]
            body = bytes(self._buf[1 : header_end + length])
            expected = x25_crc(bytes([crc_extra]), x25_crc(body))
            received = int.from_bytes(self._buf[header_end + length : header_end + length + 2], "little")
            if expected != received:
                self.bad_crc += 1
                del self._buf[:1]
                continue
            out.append(SensorFrame(msgid, sysid, compid, seq, bytes(self._buf[header_end : header_end + length])))
            del self._buf[:total]


def _find_magic(buf: bytearray) -> int:
    found = [p for p in (buf.find(MAVLINK2_MAGIC), buf.find(MAVLINK1_MAGIC)) if p >= 0]
    return min(found) if found else -1


def encode_v2(frame: SensorFrame) -> bytes:
    """Re-send as an unsigned MAVLink2 frame (same ids, payload truncated
    the MAVLink2 way)."""
    payload = frame.payload.rstrip(b"\x00") or b"\x00"
    header = struct.pack(
        "<BBBBBB3s", len(payload), 0, 0, frame.seq & 0xFF, frame.sysid, frame.compid,
        frame.msgid.to_bytes(3, "little"),
    )
    crc = x25_crc(bytes([FORWARD_CRC_EXTRA[frame.msgid]]), x25_crc(header + payload))
    return bytes([MAVLINK2_MAGIC]) + header + payload + struct.pack("<H", crc)


def ros_mavlink_fields(frame: SensorFrame) -> dict:
    """Field values for a mavros_msgs/Mavlink message (MAVLink2, framing
    OK). MAVROS rebuilds the wire frame from these, so the checksum must be
    the MAVLink2 one for the truncated payload."""
    raw = encode_v2(frame)
    payload = raw[_V2_HEADER:-2]
    padded = payload + b"\x00" * (-len(payload) % 8)
    return {
        "framing_status": 1,  # FRAMING_OK
        "magic": MAVLINK2_MAGIC,
        "len": len(payload),
        "incompat_flags": 0,
        "compat_flags": 0,
        "seq": frame.seq & 0xFF,
        "sysid": frame.sysid,
        "compid": frame.compid,
        "msgid": frame.msgid,
        "checksum": int.from_bytes(raw[-2:], "little"),
        "payload64": [int.from_bytes(padded[i : i + 8], "little") for i in range(0, len(padded), 8)],
    }


def flow_quality(payload: bytes) -> Optional[int]:
    if len(payload) > _MAX_LEN[MSG_ID_OPTICAL_FLOW]:
        return None
    return struct.unpack(_FLOW_FMT, payload[:_FLOW_LEN].ljust(_FLOW_LEN, b"\x00"))[7]


def distance_m(payload: bytes) -> Optional[float]:
    if len(payload) > _MAX_LEN[MSG_ID_DISTANCE_SENSOR]:
        return None
    return struct.unpack(_DIST_FMT, payload[:_DIST_LEN].ljust(_DIST_LEN, b"\x00"))[3] / 100.0


class Mtf01Health:
    """What the node logs every few seconds: message rates, last flow
    quality, last distance, and whether flow has gone quiet."""

    def __init__(self, stale_s: float = 1.0) -> None:
        self.stale_s = stale_s
        self.last_flow_t: Optional[float] = None
        self.flow_count = 0
        self.dist_count = 0
        self.quality: Optional[int] = None
        self.distance: Optional[float] = None

    def update(self, now: float, frame: SensorFrame) -> None:
        if frame.msgid == MSG_ID_OPTICAL_FLOW:
            self.flow_count += 1
            self.last_flow_t = now
            self.quality = flow_quality(frame.payload)
        elif frame.msgid == MSG_ID_DISTANCE_SENSOR:
            self.dist_count += 1
            self.distance = distance_m(frame.payload)

    def stale(self, now: float) -> bool:
        return self.last_flow_t is None or now - self.last_flow_t > self.stale_s

    def report(self, now: float, window_s: float) -> str:
        flow_hz = self.flow_count / window_s if window_s > 0 else 0.0
        dist_hz = self.dist_count / window_s if window_s > 0 else 0.0
        self.flow_count = self.dist_count = 0
        q = "-" if self.quality is None else str(self.quality)
        d = "-" if self.distance is None else f"{self.distance:.2f} m"
        state = "NO FLOW" if self.stale(now) else "ok"
        return f"mtf01 {state}: flow {flow_hz:.0f} Hz (quality {q}), range {dist_hz:.0f} Hz ({d})"
