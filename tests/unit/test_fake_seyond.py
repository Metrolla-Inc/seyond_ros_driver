"""Unit tier: the synthetic Robin-W of the smoke test against the SDK's packet definitions.

docker/smoke/fake_seyond.py writes InnoDataPacket records by hand; this pins its sizes and field
offsets to seyond_sdk/src/sdk_common/inno_lidar_packet.h (read as text) and its checksum to CRC32C.
The real check is in the smoke tier (seyond_node replays the file; a bad size or CRC gives no
cloud). Locally on 2026-11-21 every packet also passed the SDK's own
InnoDataPacketUtils::check_data_packet (a small C++ program linked against the built SDK).
"""

from __future__ import annotations

import re
import struct
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "docker" / "smoke"))
import fake_seyond as f  # noqa: E402

HEADER = REPO / "src/seyond_lidar_ros/src/seyond_sdk/src/sdk_common/inno_lidar_packet.h"
SIZES = {"uint8_t": 1, "int8_t": 1, "uint16_t": 2, "int16_t": 2, "uint32_t": 4, "int32_t": 4,
         "uint64_t": 8, "float": 4, "double": 8, "InnoTimestampUs": 8}


def header_text() -> str:
    if not HEADER.is_file():
        pytest.fail("the seyond_sdk submodule is not checked out: ABORT, not a pass")
    return HEADER.read_text()


def packed_size(text: str, name: str) -> int:
    body = re.search(r"DEFINE_INNO_COMPACT_STRUCT\(" + name + r"\) \{(.*?)\n\} " + name + ";", text, re.S).group(1)
    body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
    body = re.sub(r"//[^\n]*", "", body)
    body = re.sub(r"#\s*if !defined\(_MSC_VER\).*?#endif", "", body, flags=re.S)  # flexible payload
    total, bits = 0, 0
    for typ, _, count, bitfield in re.findall(
            r"^\s*([A-Za-z_][\w]*)\s+\w+(\[(\d+)\])?\s*(?::\s*(\d+))?\s*;", body, re.M):
        if bitfield:
            bits += int(bitfield)
            if bits % (SIZES[typ] * 8) == 0:
                total += bits // 8
                bits = 0
            continue
        size = SIZES[typ] if typ in SIZES else packed_size(text, typ)
        total += size * (int(count) if count else 1)
    assert bits == 0, f"{name}: unfinished bit field"
    return total


def test_sizes_match_the_sdk():
    text = header_text()
    assert packed_size(text, "InnoCommonVersion") == 6
    assert packed_size(text, "InnoCommonHeader") == f.COMMON_SIZE == 26
    assert packed_size(text, "InnoDataPacket") == f.PACKET_HEADER_SIZE == 70
    assert packed_size(text, "InnoEnXyzPoint") == f.POINT_SIZE == 40
    assert packed_size(text, "InnoCoBlockHeader") == 10 and packed_size(text, "InnoCoChannelPoint") == 4
    assert 10 + 4 * f.CO_RECEIVERS == f.CO_BLOCK_SIZE == 42  # InnoCoBlock1: "10 + 4 * 8 = 42 bytes"
    assert packed_size(text, "AngleHV") == 4 and packed_size(text, "InnoAngleHVTableVersion") == 2


def test_constants_match_the_sdk():
    text = header_text()
    assert f"kInnoMagicNumberDataPacket = 0x{f.MAGIC_DATA:X}" in text
    assert f"kInnoMajorVersionDataPacket = {f.MAJOR};" in text
    assert f"INNO_ROBINW_ITEM_TYPE_XYZ_POINTCLOUD = {f.ITEM_TYPE_ROBINW_XYZ}," in text
    assert f"INNO_LIDAR_TYPE_ROBINW = {f.LIDAR_TYPE_ROBINW}," in text
    assert f"INNO_MULTIPLE_RETURN_MODE_SINGLE = {f.MULTI_RETURN_SINGLE}," in text
    assert f"INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD = {f.ITEM_TYPE_ROBINW_COMPACT}," in text
    assert f"INNO_ROBINW_ITEM_TYPE_ANGLEHV_TABLE = {f.ITEM_TYPE_ROBINW_ANGLEHV_TABLE}," in text
    assert f"kInnoRobinWMaxSetNumber = {f.ROBINW_SETS}," in text and f"kPolygonMaxFacets = {f.FACETS};" in text
    assert "kPolygonMinAngle = - (45 * kInnoAngleUnitPerPiRad / kInnoDegreePerPiRad);" in text
    assert f.POLYGON_MIN_ANGLE == -(45 * 32768 // 180) and f.POLYGON_TABLE_SIZE == ((2 * 8192) >> 8) + 1
    # The block header's bit fields, in order: scan_id 9, in_roi 2, facet 3, reserved 2.
    assert re.search(r"uint16_t scan_id : 9;.*?uint16_t in_roi : 2;\s*uint16_t facet : 3;", text, re.S)
    assert re.search(r"uint32_t refl : 12;.*?uint32_t radius : 18;.*?uint32_t is_2nd_return: 1;.*?uint32_t firing: 1;",
                     text, re.S)


def test_crc32c():
    assert f.crc32c(b"123456789") ^ 0xFFFFFFFF == 0xE3069283  # the CRC-32C check value


def test_packet_layout_and_checksum():
    pkt = next(f.frames(1, 2, 5))
    magic, major, minor, _, checksum, size = struct.unpack_from("<HBBHII", pkt, 0)
    assert (magic, major, minor, size, len(pkt)) == (0x176A, 4, 0, 70 + 5 * 40, 270)
    # InnoPacketReader::calculate_packet_crc32: version, then everything from the size field on.
    assert checksum == f.crc32c(pkt[:6] + pkt[f.SIZE_OFFSET:]) ^ 0xFFFFFFFF
    type_items = struct.unpack_from("<I", pkt, 26 + 12)[0]
    assert type_items & 0xFF == 8 and type_items >> 8 == 5
    assert struct.unpack_from("<H", pkt, 26 + 16)[0] == 40  # item_size


def test_every_point_is_at_the_range():
    for pkt in f.frames(2, 3, 50):
        for i in range(struct.unpack_from("<I", pkt, 38)[0] >> 8):
            x, y, z, r = struct.unpack_from("<ffff", pkt, 70 + 40 * i)
            assert abs((x * x + y * y + z * z) ** 0.5 - f.RANGE_M) < 1e-4 and r == f.RANGE_M


def test_frames_and_sub_sequences():
    pkts = list(f.frames(3, 4, 2))
    idx = [struct.unpack_from("<QHH", p, 26) for p in pkts]
    assert idx == [(fr, 0, s) for fr in range(3) for s in range(4)]
    stamps = sorted({struct.unpack_from("<d", p, 16)[0] for p in pkts})
    assert [b - a for a, b in zip(stamps, stamps[1:])] == [f.FRAME_US, f.FRAME_US]


def test_pcap_frames_carry_one_packet_per_udp_datagram_to_the_port():
    pkts = list(f.frames(2, 2, 3))
    data = f.pcap_file(pkts, 8011)
    assert struct.unpack_from("<IHHiIII", data, 0) == (0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)
    offset, found = 24, []
    while offset < len(data):
        _, _, caplen, length = struct.unpack_from("<IIII", data, offset)
        frame = data[offset + 16: offset + 16 + caplen]
        assert caplen == length == len(frame)
        assert struct.unpack_from("!H", frame, 12)[0] == 0x0800
        ip = frame[14:]
        assert ip[0] == 0x45 and ip[9] == 17 and struct.unpack_from("!H", ip, 6)[0] == 0x4000
        assert struct.unpack_from("!H", ip, 2)[0] == len(ip) and f.ip_checksum(ip[:20]) == 0
        assert struct.unpack_from("!H", ip, 22)[0] == 8011
        found.append(ip[28:])
        offset += 16 + caplen
    assert found == pkts


def test_compact_packets_and_blocks():
    pkts = list(f.frames(2, 2, 16, "compact"))
    assert len(pkts) == 4
    for n, pkt in enumerate(pkts):
        size = struct.unpack_from("<I", pkt, 10)[0]
        type_items, item_size = struct.unpack_from("<IH", pkt, 38)
        # get_data_packet_size for a compact type, single return: header + items * InnoCoBlock1.
        assert (type_items & 0xFF, type_items >> 8, item_size, size, len(pkt)) == (13, 2, 42, 70 + 2 * 42, 154)
        assert struct.unpack_from("<I", pkt, 6)[0] == f.crc32c(pkt[:6] + pkt[f.SIZE_OFFSET:]) ^ 0xFFFFFFFF
        for b in range(2):
            p_angle, _, _, _, bits = struct.unpack_from("<hhHHH", pkt, 70 + 42 * b)
            assert -8192 <= p_angle <= 8192 and bits & 0x1FF < f.ROBINW_SETS and (bits >> 11) & 7 < f.FACETS
            for r in range(8):
                word = struct.unpack_from("<I", pkt, 70 + 42 * b + 10 + 4 * r)[0]
                assert (word >> 12) & 0x3FFFF == f.RANGE_M * 400  # 1/400 m


def test_the_table_spans_the_field_of_view():
    table = f.hv_table()
    entries = struct.unpack_from(f"<{4 * 65 * 6 * 8 * 2}h", table, 80)
    v, h = entries[0::2], entries[1::2]
    unit = 32768 / 180
    assert round(min(h) / unit, 1) == -f.TABLE_H_DEG and round(max(h) / unit, 1) == f.TABLE_H_DEG
    assert round(min(v) / unit, 1) == -f.TABLE_V_DEG and round(max(v) / unit, 1) == f.TABLE_V_DEG
    assert table[-512:] == bytes(512)


def test_regression_recordings_are_the_writer_output():
    """tests/regression/recordings/ (mounted by the smoke tier's goldens) is fake_seyond output."""
    pkts = list(f.frames(3, 2, 4))
    here = REPO / "tests" / "regression" / "recordings"
    assert (here / "robin-w.pcap").read_bytes() == f.pcap_file(pkts, 8010)
    assert (here / "robin-w.pcapng").read_bytes() == f.pcapng_file(pkts, 8010)
    assert (here / "robin-w-compact.pcap").read_bytes() == f.pcap_file(list(f.frames(3, 2, 16, "compact")), 8010)
    assert (here / "robin-w.hvtable").read_bytes() == f.hv_table()


def test_regression_recordings_are_tracked():
    """Past bug (first push of recording playback): .gitignore's *.pcap kept robin-w.pcap out of
    the commit, so CI had no fixture while every local run passed."""
    import subprocess
    if not (REPO / ".git").exists():
        pytest.skip("not a git checkout")
    tracked = subprocess.run(["git", "-C", str(REPO), "ls-files", "tests/regression/recordings"],
                             capture_output=True, text=True, check=True).stdout.split()
    assert sorted(tracked) == ["tests/regression/recordings/robin-w-compact.pcap",
                               "tests/regression/recordings/robin-w.hvtable",
                               "tests/regression/recordings/robin-w.pcap",
                               "tests/regression/recordings/robin-w.pcapng"]
