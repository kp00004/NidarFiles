"""MTF-01 bridge: parse the sensor's MAVLink, forward only flow/range,
re-frame as MAVLink2 that a real MAVLink stack (pymavlink) accepts."""
import struct

import pytest

from nidar_autonomy.mtf01_bridge_logic import (
    MSG_ID_DISTANCE_SENSOR,
    MSG_ID_OPTICAL_FLOW,
    Mtf01Health,
    Mtf01Parser,
    SensorFrame,
    distance_m,
    encode_v2,
    flow_quality,
    ros_mavlink_fields,
)
from nidar_autonomy.telem_command_codec import x25_crc

FLOW_CRC, DIST_CRC, HB_CRC = 175, 85, 50


def v1(msgid, payload, crc_extra, sysid=200, compid=158, seq=0):
    header = bytes([len(payload), seq, sysid, compid, msgid])
    crc = x25_crc(bytes([crc_extra]), x25_crc(header + payload))
    return b"\xfe" + header + payload + struct.pack("<H", crc)


def v2(msgid, payload, crc_extra, sysid=200, compid=158, seq=0):
    header = struct.pack("<BBBBBB3s", len(payload), 0, 0, seq, sysid, compid, msgid.to_bytes(3, "little"))
    crc = x25_crc(bytes([crc_extra]), x25_crc(header + payload))
    return b"\xfd" + header + payload + struct.pack("<H", crc)


def flow_payload(quality=120, ground=0.17):
    return struct.pack("<QfffhhBB", 123456, 0.01, -0.02, ground, 5, -3, 0, quality)


def dist_payload(cm=17):
    return struct.pack("<IHHHBBBB", 1000, 1, 800, cm, 0, 0, 25, 0)


def test_v1_and_v2_flow_and_range_are_returned():
    p = Mtf01Parser()
    frames = p.feed(v1(100, flow_payload(), FLOW_CRC) + v2(132, dist_payload(), DIST_CRC))
    assert [f.msgid for f in frames] == [MSG_ID_OPTICAL_FLOW, MSG_ID_DISTANCE_SENSOR]
    assert flow_quality(frames[0].payload) == 120
    assert distance_m(frames[1].payload) == pytest.approx(0.17)
    assert frames[0].sysid == 200 and frames[0].compid == 158


def test_heartbeat_and_garbage_dropped_frames_after_still_found():
    hb = v2(0, bytes(9), HB_CRC)
    stream = b"\x00\x13junk" + hb + v2(100, flow_payload(), FLOW_CRC) + b"\xfd\x01" + v1(132, dist_payload(), DIST_CRC)
    frames = Mtf01Parser().feed(stream)
    assert [f.msgid for f in frames] == [100, 132]


def test_bad_crc_rejected_and_counted():
    bad = bytearray(v2(100, flow_payload(), FLOW_CRC))
    bad[-1] ^= 0xFF
    p = Mtf01Parser()
    frames = p.feed(bytes(bad) + v2(100, flow_payload(7), FLOW_CRC))
    assert len(frames) == 1 and flow_quality(frames[0].payload) == 7
    assert p.bad_crc >= 1


def test_split_across_reads():
    data = v1(100, flow_payload(), FLOW_CRC) * 3
    p = Mtf01Parser()
    got = []
    for i in range(0, len(data), 5):
        got += p.feed(data[i : i + 5])
    assert len(got) == 3


def test_reencoded_frame_is_valid_mavlink2_for_pymavlink():
    mavutil = pytest.importorskip("pymavlink.mavutil")
    from pymavlink.dialects.v20 import ardupilotmega as mav2

    frame = Mtf01Parser().feed(v1(100, flow_payload(88, 0.42), FLOW_CRC, seq=9))[0]
    mav = mav2.MAVLink(None)
    msg = mav.parse_char(encode_v2(frame))
    assert msg.get_type() == "OPTICAL_FLOW"
    assert msg.quality == 88 and msg.ground_distance == pytest.approx(0.42)
    assert msg.get_srcSystem() == 200 and msg.get_seq() == 9


def test_parses_pymavlink_built_v2_frames():
    pytest.importorskip("pymavlink.mavutil")
    from pymavlink.dialects.v20 import ardupilotmega as mav2

    mav = mav2.MAVLink(None, srcSystem=200, srcComponent=158)
    raw = mav.distance_sensor_encode(5, 1, 800, 31, 0, 0, 25, 0).pack(mav)
    frame = Mtf01Parser().feed(raw)[0]
    assert frame.msgid == 132 and distance_m(frame.payload) == pytest.approx(0.31)


def test_ros_fields_rebuild_the_same_wire_frame():
    frame = SensorFrame(100, 200, 158, 4, flow_payload())
    f = ros_mavlink_fields(frame)
    payload = b"".join(w.to_bytes(8, "little") for w in f["payload64"])[: f["len"]]
    rebuilt = (
        bytes([f["magic"], f["len"], f["incompat_flags"], f["compat_flags"], f["seq"], f["sysid"], f["compid"]])
        + f["msgid"].to_bytes(3, "little")
        + payload
        + struct.pack("<H", f["checksum"])
    )
    assert rebuilt == encode_v2(frame)
    assert f["framing_status"] == 1 and f["magic"] == 0xFD


def test_health_reports_rates_and_stale():
    h = Mtf01Health(stale_s=1.0)
    assert h.stale(0.0)
    for i in range(50):
        h.update(i * 0.1, SensorFrame(100, 1, 1, 0, flow_payload(99)))
    h.update(4.9, SensorFrame(132, 1, 1, 0, dist_payload(20)))
    line = h.report(5.0, 5.0)
    assert "ok" in line and "10 Hz" in line and "quality 99" in line and "0.20 m" in line
    assert h.stale(6.5)
    assert "NO FLOW" in h.report(6.5, 5.0)


def test_false_start_with_huge_length_does_not_stall():
    # flow_y = -3 is "fd ff" on the wire: a fake MAVLink2 start with length
    # 255 inside a corrupted frame must not hold back the next good frame.
    bad = bytearray(v2(100, flow_payload(), FLOW_CRC))
    bad[-1] ^= 0xFF
    frames = Mtf01Parser().feed(bytes(bad) + b"\xfd\xff\x00" + v2(100, flow_payload(5), FLOW_CRC))
    assert [flow_quality(f.payload) for f in frames] == [5]
