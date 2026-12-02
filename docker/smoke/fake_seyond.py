#!/usr/bin/env python3
"""Synthetic Seyond Robin-W data for the smoke test: an .inno_pc file the driver replays.

No recording of a Seyond sensor exists in Metrolla's repos, so this writes one from the SDK's own
packet definitions (seyond_sdk/src/sdk_common/inno_lidar_packet.h, all structs packed):

  InnoCommonHeader  26 B  magic 0x176A, version 4.0, CRC32C checksum, size, source/sync nibbles,
                          lidar_type (1 = Robin-W), ts_start_us (double), lidar_mode, lidar_status
  InnoDataPacket    +44 B idx (frame), sub_idx, sub_seq, type:8|item_number:24, item_size, topic,
                          flag bits, roi angles, extend_reserved[4]   (70 B in all)
  InnoEnXyzPoint    40 B  x y z radius (float), ts_10us, scan_id, scan_idx, timestamp_s (double),
                          reflectance, intensity, facet, channel, firing, in_roi, is_2nd_return,
                          multi_return

Packets are INNO_ROBINW_ITEM_TYPE_XYZ_POINTCLOUD (type 8), single return, or with --data compact
INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD (type 13, what a real Robin-W sends):

  InnoCoBlockHeader 10 B  p_angle, g_angle (int16), ts_10us, scan_idx, scan_id:9|in_roi:2|facet:3
  InnoCoChannelPoint 4 B  refl:12|radius:18 (1/400 m)|is_2nd_return:1|firing:1, 8 per block (42 B)

A compact block carries no direction: the SDK takes each receiver's angles from the sensor's angle
table (inno_lidar_packet_utils.h get_block_full_angles_interpolate_impl), which --hv-table FILE
writes: one InnoDataPacket of type 100 (INNO_ROBINW_ITEM_TYPE_ANGLEHV_TABLE) whose payload is an
InnoAngleHVTable (version 0.1, id 0, AngleHV table[4 facets][65][6 sets][8 receivers], reserved 512),
50,512 bytes in all, as GET :8010/command/?get_anglehv_table returns it. The synthetic table spreads
the receivers from -55 to 55 degrees across and -12.5 to 12.5 degrees up; every point is RANGE_M
away, so a cloud converted with the table has its points at that range in that field of view.

The checksum is the
SDK's InnoPacketReader::calculate_packet_crc32: CRC32C (the SSE4.2 crc32 instruction, start
0xffffffff, final xor) over the 6 version bytes and everything from the size field on. A file is
packets back to back (FileInput::read_packet_). Every point is RANGE_M from the sensor.

With --format pcap the same packets are written as a classic pcap file (little-endian, microsecond
timestamps, link type Ethernet), one packet per UDP/IPv4 datagram from the sensor (172.168.1.10,
UDP 8010) to the host (172.168.1.100, UDP --port), DF set, as a sensor streams them: what the SDK's
PcapInput (stage_client_read_pcap.cpp) reads, the UDP payload being exactly one InnoDataPacket.
--format pcapng writes the same frames as pcapng, which the driver image refuses.

Usage: fake_seyond.py OUTPUT [--format inno_pc|pcap|pcapng] [--port 8010] [--frames 60]
                      [--packets-per-frame 10] [--points-per-packet 200] [--data xyz|compact]
                      [--hv-table TABLE_FILE]
"""

from __future__ import annotations

import argparse
import math
import struct

MAGIC_DATA = 0x176A
MAJOR, MINOR = 4, 0  # kInnoMajorVersionDataPacket, kInnoMinorVersionDataPacket
LIDAR_TYPE_ROBINW = 1
ITEM_TYPE_ROBINW_XYZ = 8
ITEM_TYPE_ROBINW_COMPACT = 13
ITEM_TYPE_ROBINW_ANGLEHV_TABLE = 100
CO_BLOCK_SIZE = 42  # InnoCoBlock1: 10-byte header and 8 InnoCoChannelPoint
CO_RECEIVERS = 8  # kMaxReceiverInSet
ROBINW_SETS = 6  # kInnoRobinWMaxSetNumber
FACETS = 4  # kPolygonMaxFacets
POLYGON_TABLE_SIZE = 65  # kPolygonTableSize
POLYGON_MIN_ANGLE = -8192  # kPolygonMinAngle, 1/32768 pi
ANGLE_UNITS_PER_DEGREE = 32768 / 180  # kInnoAngleUnitPerDegree
DISTANCE_UNITS_PER_M = 400  # kInnoDistanceUnitPerMeter400
TABLE_H_DEG, TABLE_V_DEG = 55.0, 12.5  # the synthetic table's half field of view
MULTI_RETURN_SINGLE = 1
COMMON_SIZE = 26
PACKET_HEADER_SIZE = 70
POINT_SIZE = 40
SIZE_OFFSET = 10  # offsetof(InnoCommonHeader, size)
RANGE_M = 10.0
SCAN_LINES = 192  # Robin-W
FRAME_US = 100_000  # 10 Hz
START_US = 1_767_323_045_000_000.0  # 2026-01-02 03:04:05 UTC, as the Hesai fake

_CRC32C = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (_c >> 1) ^ 0x82F63B78 if _c & 1 else _c >> 1
    _CRC32C.append(_c)


def crc32c(data: bytes, crc: int = 0xFFFFFFFF) -> int:
    for b in data:
        crc = _CRC32C[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc


def point(frame: int, n: int, per_frame: int, ts_10us: int) -> bytes:
    """Point n of a frame: azimuth -60..60 deg across the frame, elevation by scan line."""
    scan_id = n % SCAN_LINES
    az = math.radians(-60.0 + 120.0 * n / max(per_frame - 1, 1))
    el = math.radians(-12.0 + 24.0 * scan_id / (SCAN_LINES - 1))
    x = RANGE_M * math.cos(el) * math.cos(az)
    y = RANGE_M * math.cos(el) * math.sin(az)
    z = RANGE_M * math.sin(el)
    refl = (n * 7 + frame) % 256
    return struct.pack("<ffffHHHdHHBBBBBB", x, y, z, RANGE_M, ts_10us, scan_id, n // SCAN_LINES,
                       0.0, refl, refl, n % 5, n % 4, 0, 0, 0, 0)


def packet(frame: int, sub_seq: int, kind: int, items: list[bytes], item_size: int,
           ts_start_us: float, flags: int, major: int = MAJOR, minor: int = MINOR,
           lidar_type: int = LIDAR_TYPE_ROBINW, lidar_mode: int = 3) -> bytes:
    """An InnoDataPacket with its CRC32C (InnoPacketReader::calculate_packet_crc32)."""
    size = PACKET_HEADER_SIZE + sum(len(item) for item in items)
    rest = struct.pack("<I", size)
    rest += struct.pack("<BB", 0 | (0 << 4), lidar_type)  # source_id 0, sync type 0
    rest += struct.pack("<d", ts_start_us)
    rest += struct.pack("<BB", lidar_mode, 0)  # lidar_mode, lidar_status
    rest += struct.pack("<QHH", frame, 0, sub_seq)
    rest += struct.pack("<IHI", kind | (len(items) << 8), item_size, 0)
    rest += struct.pack("<Hhh", flags, 0, 0)
    rest += b"\0" * 16  # extend_reserved[4]
    rest += b"".join(items)
    version = struct.pack("<HBBH", MAGIC_DATA, major, minor, 0)
    checksum = crc32c(version + rest) ^ 0xFFFFFFFF
    out = version + struct.pack("<I", checksum) + rest
    assert len(out) == size, (len(out), size)
    return out


def frame_flags(sub_seq: int, last: bool) -> int:
    flags = (1 << 1)  # use_reflectance
    flags |= MULTI_RETURN_SINGLE << 2
    if last:
        flags |= (1 << 7) | (1 << 8)  # is_last_sub_frame, is_last_sequence
    if sub_seq == 0:
        flags |= 1 << 11  # is_first_sub_frame
    return flags


def data_packet(frame: int, sub_seq: int, points: list[bytes], ts_start_us: float,
                last: bool) -> bytes:
    return packet(frame, sub_seq, ITEM_TYPE_ROBINW_XYZ, points, POINT_SIZE, ts_start_us,
                  frame_flags(sub_seq, last))


def co_block(frame: int, n: int, per_frame: int, ts_10us: int) -> bytes:
    """Block n of a compact frame: the polygon sweeps across the frame, scan sets and facets in turn;
    8 receivers, each RANGE_M away."""
    p_angle = POLYGON_MIN_ANGLE + 16 + (2 * -POLYGON_MIN_ANGLE - 32) * n // max(per_frame - 1, 1)
    scan_id, facet = n % ROBINW_SETS, (n // ROBINW_SETS) % FACETS
    header = struct.pack("<hhHHH", p_angle, 0, ts_10us, n // ROBINW_SETS, scan_id | (facet << 11))
    radius = int(RANGE_M * DISTANCE_UNITS_PER_M)
    points = b"".join(struct.pack("<I", ((n * 7 + frame + r) % 256) | (radius << 12) | (1 << 31))
                      for r in range(CO_RECEIVERS))
    return header + points


def compact_packet(frame: int, sub_seq: int, blocks: list[bytes], ts_start_us: float,
                   last: bool) -> bytes:
    return packet(frame, sub_seq, ITEM_TYPE_ROBINW_COMPACT, blocks, CO_BLOCK_SIZE, ts_start_us,
                  frame_flags(sub_seq, last))


def frames(count: int, packets_per_frame: int, points_per_packet: int, data: str = "xyz"):
    """xyz: points_per_packet InnoEnXyzPoint; compact: points_per_packet // 8 blocks of 8 points."""
    per_packet = points_per_packet if data == "xyz" else max(points_per_packet // CO_RECEIVERS, 1)
    per_frame = packets_per_frame * per_packet
    for f in range(count):
        ts = START_US + f * FRAME_US
        for p in range(packets_per_frame):
            items = []
            for k in range(per_packet):
                n = p * per_packet + k
                if data == "xyz":
                    items.append(point(f, n, per_frame, ts_10us=n * 5))  # 50 us apart
                else:
                    items.append(co_block(f, n, per_frame, ts_10us=n * 5))
            last = p == packets_per_frame - 1
            yield (data_packet if data == "xyz" else compact_packet)(f, p, items, ts, last)


def hv_table() -> bytes:
    """A Robin-W angle table as the sensor sends it (type 100, version 0.1, 50,512 bytes; header
    fields as a real Robin-W's reply: packet version 0.0, lidar_type 0, flags 0x880)."""
    entries = []
    for _facet in range(FACETS):
        for h in range(POLYGON_TABLE_SIZE):
            h_deg = -TABLE_H_DEG + 2 * TABLE_H_DEG * h / (POLYGON_TABLE_SIZE - 1)
            for s in range(ROBINW_SETS):
                for r in range(CO_RECEIVERS):
                    line = s * CO_RECEIVERS + r
                    v_deg = -TABLE_V_DEG + 2 * TABLE_V_DEG * line / (ROBINW_SETS * CO_RECEIVERS - 1)
                    entries.append(struct.pack("<hh", round(v_deg * ANGLE_UNITS_PER_DEGREE),
                                               round(h_deg * ANGLE_UNITS_PER_DEGREE)))
    payload = struct.pack("<BBQ", 0, 1, 0) + b"".join(entries) + b"\0" * 512
    return packet(0, 0, ITEM_TYPE_ROBINW_ANGLEHV_TABLE, [payload], len(payload), 0.0,
                  (1 << 7) | (1 << 11), major=0, minor=0, lidar_type=0, lidar_mode=0)


SENSOR_ADDR = bytes([172, 168, 1, 10])
HOST_ADDR = bytes([172, 168, 1, 100])
SENSOR_MAC = bytes.fromhex("02005e000a01")  # locally administered
HOST_MAC = bytes.fromhex("02005e000a02")
SENSOR_UDP_PORT = 8010


def ip_checksum(header: bytes) -> int:
    total = sum(struct.unpack(f"!{len(header) // 2}H", header))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return ~total & 0xFFFF


def ethernet_frame(payload: bytes, port: int, ident: int) -> bytes:
    """Ethernet II / IPv4 (DF, no options) / UDP (checksum 0: none) carrying payload to port."""
    udp = struct.pack("!HHHH", SENSOR_UDP_PORT, port, 8 + len(payload), 0) + payload
    ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), ident & 0xFFFF, 0x4000, 64, 17, 0,
                     SENSOR_ADDR, HOST_ADDR)
    ip = ip[:10] + struct.pack("!H", ip_checksum(ip)) + ip[12:]
    return HOST_MAC + SENSOR_MAC + struct.pack("!H", 0x0800) + ip + udp


def pcap_file(packets, port: int) -> bytes:
    """Classic pcap: header (magic d4 c3 b2 a1, 2.4, snaplen 65535, Ethernet), 16-byte records."""
    out = [struct.pack("<IHHiIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1)]
    for n, pkt in enumerate(packets):
        frame = ethernet_frame(pkt, port, n)
        ts = int(START_US) + n * 500
        out.append(struct.pack("<IIII", ts // 1_000_000, ts % 1_000_000, len(frame), len(frame)))
        out.append(frame)
    return b"".join(out)


def _block(kind: int, body: bytes) -> bytes:
    body += b"\0" * (-len(body) % 4)
    length = 12 + len(body)
    return struct.pack("<II", kind, length) + body + struct.pack("<I", length)


def pcapng_file(packets, port: int) -> bytes:
    """pcapng: section header, one Ethernet interface, enhanced packet blocks."""
    out = [_block(0x0A0D0D0A, struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1)),
           _block(1, struct.pack("<HHI", 1, 0, 65535))]
    for n, pkt in enumerate(packets):
        frame = ethernet_frame(pkt, port, n)
        ts = int(START_US) + n * 500
        out.append(_block(6, struct.pack("<IIIII", 0, ts >> 32, ts & 0xFFFFFFFF, len(frame),
                                         len(frame)) + frame))
    return b"".join(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("output")
    ap.add_argument("--frames", type=int, default=60)
    ap.add_argument("--packets-per-frame", type=int, default=10)
    ap.add_argument("--points-per-packet", type=int, default=200)
    ap.add_argument("--format", choices=("inno_pc", "pcap", "pcapng"), default="inno_pc")
    ap.add_argument("--port", type=int, default=SENSOR_UDP_PORT, help="UDP destination (pcap)")
    ap.add_argument("--data", choices=("xyz", "compact"), default="xyz")
    ap.add_argument("--hv-table", help="also write the angle table the compact data needs here")
    a = ap.parse_args()
    packets = list(frames(a.frames, a.packets_per_frame, a.points_per_packet, a.data))
    n = len(packets)
    if a.hv_table:
        with open(a.hv_table, "wb") as out:
            out.write(hv_table())
    with open(a.output, "wb") as out:
        if a.format == "pcap":
            out.write(pcap_file(packets, a.port))
        elif a.format == "pcapng":
            out.write(pcapng_file(packets, a.port))
        else:
            out.write(b"".join(packets))
    print(f"fake_seyond: wrote {n} {a.data} packets ({a.format}), {a.frames} frames of "
          f"{a.packets_per_frame * a.points_per_packet} points at {RANGE_M} m to {a.output}"
          + (f", the angle table to {a.hv_table}" if a.hv_table else ""))


if __name__ == "__main__":
    main()
