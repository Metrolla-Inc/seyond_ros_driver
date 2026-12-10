#!/usr/bin/env python3
"""Environment contract of the Metrolla Seyond driver image (opt-in: METROLLA_DRIVER_CONTRACT=1).

Reads the container's environment, refuses to start on any value it does not understand, renders
the driver's YAML configuration (the vendor format of src/seyond_lidar_ros/config/config.yaml, one
lidar) and (subcommand ``run``) execs ``seyond_node`` with the ROS parameter ``config_path``
pointing at the rendered file, so the node reads exactly that file and is the process that receives
SIGTERM.

Standard library only: it runs in the image before the driver and in the unit and regression tests
outside the image, where there is no ROS.

With RECORDING_FILE set (recording playback), the driver replays a classic pcap file under
/var/lib/metrolla/recordings/ instead of a sensor and never contacts one; the file is checked here,
before the driver starts, against what the SDK's pcap reader can read (see inspect_recording). A
recording of compact (sphere) data also needs the sensor's angle table, RECORDING_METADATA (see
check_hv_table). With RECORDING_STATE_FILE the playback state (playing/ended, loops_done) is written
there: first here, before the driver starts, then by the driver (recording_state.hpp).

MIN_RANGE and MAX_RANGE (live and recording alike) render the driver's min_range and max_range.

Subcommands:
  run            validate, write the configuration, exec the driver (the default)
  check [--json] validate and print what ``run`` would write and exec; nothing is started
  selfcheck      for the image build: a configuration renders, the driver binary exists

Exit codes: 0 ok; 1 refused (a value this image does not understand, nowhere to write, or an
unknown command).
"""

from __future__ import annotations

import difflib
import hashlib
import ipaddress
import json
import math
import os
import re
import stat
import struct
import sys
import tempfile
import time
from collections import Counter
from dataclasses import dataclass, field
from typing import Mapping

PROG = "seyond-driver"
EXIT_OK = 0
EXIT_REFUSED = 1
EXIT_USAGE = 1

# Paths inside the image (Dockerfile: WORKDIR /opt/metrolla/seyond, COPY . ., build.bash = colcon
# build without --merge-install, so the package installs under install/seyond).
WORKSPACE = "/opt/metrolla/seyond"
DRIVER_NODE = WORKSPACE + "/install/seyond/lib/seyond/seyond_node"
NODE_NAME = "seyond"  # rclcpp::Node::make_shared("seyond", ...) in ros2_driver_adapter.hpp
DEFAULT_RUN_DIR = "/tmp/seyond"
DEFAULT_ROS_HOME = "/tmp/ros"

DEFAULT_DATA_PORT = 8010  # vendor config.yaml udp_port
DEFAULT_DEVICE_PORT = 8010  # vendor config.yaml port (the sensor's TCP command port)
MIN_PORT = 1024
MAX_PORT = 65535
DEFAULT_FRAME_ID = "seyond"  # vendor config.yaml frame_id
# Relative on purpose: without SENSOR_ID it resolves to /iv_points, the vendor value the stack
# reads; with SENSOR_ID it follows the node's namespace, so two sensors never share a topic.
DEFAULT_TOPIC = "iv_points"
# MIN_RANGE / MAX_RANGE: points nearer or farther (the point's radius, metres) are dropped by the
# driver (driver_lidar.cc point_xyz_data_parse). The defaults are the vendor config.yaml values.
DEFAULT_MIN_RANGE = 0.1  # vendor config.yaml min_range
DEFAULT_MAX_RANGE = 2000.0  # vendor config.yaml max_range

TRUE_WORDS = ("1", "true", "yes", "on")
FALSE_WORDS = ("0", "false", "no", "off")
# TIME_MODE -> the Metrolla driver key time_source (src/driver/time_source.hpp), live sensors only.
# auto: the sensor's clock (the packets' ts_start_us) while every data packet says the sensor is synced
# (timestamp_sync_type GPS_LOCKED 4, PTP_LOCKED 7 or NTP_LOCKED 11, and a time after 2000-01-01),
# else this host's clock at the frame's first packet. host: always this host's clock. sensor: always
# the sensor's clock (the vendor driver; an unsynced sensor stamps from 1970). gps, ptp and ntp are
# accepted as before and mean sensor: the sensor's clock, synchronised that way (this image does not
# program the sensor's time source).
TIME_MODES = ("auto", "host", "sensor", "gps", "ptp", "ntp")
DEFAULT_TIME_MODE = "auto"
TIME_SOURCES = {"auto": "auto", "host": "host", "sensor": "sensor", "gps": "sensor", "ptp": "sensor",
                "ntp": "sensor"}

# Recording playback (RECORDING_FILE). The product mounts recordings read-only at this directory.
RECORDINGS_DIR = "/var/lib/metrolla/recordings/"
# Where RECORDINGS_DIR is on this machine's file system: the same path in the image; the tests point
# it at a fixture directory so that the rendered path stays the product's.
RECORDINGS_FS_ROOT = RECORDINGS_DIR
RECORDING_FORMATS = ("pcap",)
# driver_lidar.cc pcap_playback_process: the path must fit InputParam.pcap_param.filename[256].
MAX_RECORDING_PATH = 255
# How much of the file the start-up check reads looking for packets to DATA_PORT.
SCAN_BYTES = 64 * 1024 * 1024
# stage_client_read_pcap.h: char pcap_pkt_data_[UDP_PACKET_MAX_SIZE], filled with fread(caplen).
SDK_MAX_CAPLEN = 65536
# RECORDING_STATE_FILE: where the playback state is written. The product mounts a writable directory
# here (the root file system is read-only); the tests point STATE_FS_ROOT at a temporary one. The
# same directory and name rule as the Hesai image (HesaiLidar_ROS_2.0 docker/hesai_env.py), so the
# host renders one rule for every vendor.
STATE_DIR = "/run/metrolla/recording-state/"
STATE_FS_ROOT = STATE_DIR
# The node is told the start time of the play through its environment (the first state is written
# here, before the node starts, and the node keeps that start time). The Hesai image's name.
STARTED_AT_ENV = "METROLLA_RECORDING_STARTED_AT"
PCAP_HEADER = struct.Struct("<IHHiIII")  # PcapHeader (24 B), read in host order (little-endian)
PCAP_RECORD = struct.Struct("<QII")  # PcapPktHeader (16 B): ts (unused by the SDK), caplen, len
LINKTYPES = {1: "EN10MB", 113: "LINUX_SLL"}  # the only two read_next_packet_ handles
# Point-cloud packet types (enum InnoItemType, inno_lidar_packet.h; the byte at offset 38 of an
# InnoDataPacket, whose first two bytes are kInnoMagicNumberDataPacket 0x176A, little-endian). The
# driver (driver_lidar.cc convert_and_parse) converts CHECK_SPHERE_POINTCLOUD_DATA types to XYZ and
# takes CHECK_XYZ_POINTCLOUD_DATA types as they are; of the sphere types, the compact ones
# (CHECK_CO_SPHERE_POINTCLOUD_DATA) carry no angles: their blocks index the sensor's angle table.
# The others carry their angles in the block header and need no table.
DATA_MAGIC = b"\x6a\x17"
COMPACT_TYPES = {13: "Robin-W", 16: "Robin-ELITE", 19: "Robin-E2X", 22: "Hummingbird", 25: "Robin-E2"}
SPHERE_TYPES = {1: "Falcon", 7: "Robin-W", 9: "Falcon-K2"}
XYZ_TYPES = {4: "Falcon", 8: "Robin-W", 10: "Falcon-K2", 15: "Robin-ELITE", 18: "Robin-E2X",
             21: "Hummingbird", 24: "Robin-E2"}

CONTRACT_SWITCH = "METROLLA_DRIVER_CONTRACT"
CONTRACT_VERSIONS = ("1",)


# --------------------------------------------------------------------------------------------
# Models: the sensors the SDK's README lists (seyond_sdk/README.md "Supported Lidar"), except the
# HB-D1, which this image's driver does not run (the -hb / -unified images use the vendor's deb).
# Nothing in the rendered configuration depends on the model: the SDK identifies the sensor from
# its packets. The model is checked so that a wrong deployment fails loudly.
# --------------------------------------------------------------------------------------------

MODELS = {"robinw": "Robin-W", "robinelite": "Robin-ELITE", "robine1x": "Robin-ELITE",
          "robine2": "Robin-E2", "falconk1": "Falcon-K1", "falconk2": "Falcon-K2",
          "falconk24": "Falcon-K24"}
REFUSED_MODELS = {
    "hbd1": "is a Hummingbird, which this image's driver does not run; use the -hb image (legacy "
            "mode only)",
    "hummingbird": "is a Hummingbird, which this image's driver does not run; use the -hb image "
                   "(legacy mode only)",
    "hb": "is a Hummingbird, which this image's driver does not run; use the -hb image (legacy "
          "mode only)",
    "robin": "is ambiguous: robin-w, robin-elite or robin-e2",
    "falcon": "is ambiguous: falcon-k1, falcon-k2 or falcon-k24",
}


def normalise_model(value: str) -> str:
    """Lowercase, without an optional 'seyond-' prefix, '-' and '_' removed. Anything else (a space,
    a dot) is kept, so it cannot match a model and the name is refused."""
    key = value.lower()
    if key.startswith("seyond-") or key.startswith("seyond_"):
        key = key[len("seyond-"):]
    return key.replace("-", "").replace("_", "")


def model_list() -> str:
    return "robin-w, robin-elite (robin-e1x), robin-e2, falcon-k1, falcon-k2, falcon-k24"


# --------------------------------------------------------------------------------------------
# Environment variables.
# --------------------------------------------------------------------------------------------

REQUIRED = ("LIDAR_MODEL", "SENSOR_IP")
OPTIONAL = ("SENSOR_ID", "DATA_PORT", "DEVICE_PORT", "HOST_IP", "FRAME_ID", "POINTCLOUD_TOPIC",
            "TIME_MODE", "PUBLISH_SCAN", "SEYOND_RUN_DIR", "MIN_RANGE", "MAX_RANGE", "RECORDING_FILE",
            "RECORDING_FORMAT", "RECORDING_LOOP", "RECORDING_STAMPS", "RECORDING_METADATA",
            "RECORDING_STATE_FILE")
COMPAT = ("DUAL_LIDAR",)  # this image's legacy dual flag: only false in contract mode
# Names of the shared contract that this image refuses (always, any value): none today.
NOT_HERE: tuple[str, ...] = ()
KNOWN = REQUIRED + OPTIONAL + COMPAT + NOT_HERE
ALIASES = {"LIDAR_IP": "SENSOR_IP", "LIDAR_IPS": "SENSOR_IP", "DEVICE_IP": "SENSOR_IP",
           "LIDAR_TYPE": "LIDAR_MODEL", "SENSOR_MODEL": "LIDAR_MODEL", "FRAME_TOPIC": "POINTCLOUD_TOPIC",
           "TIME_SERVICE": "TIME_MODE", "HOST_ADDRESS": "HOST_IP", "UDP_PORT": "DATA_PORT",
           "LIDAR_PORT": "DEVICE_PORT", "SENSOR_PORT": "DATA_PORT", "LIDAR_NAME": "SENSOR_ID",
           "POINT_CLOUD_TOPIC": "POINTCLOUD_TOPIC", "MIN_DISTANCE": "MIN_RANGE",
           "MAX_DISTANCE": "MAX_RANGE", "RECORDING_STATE": "RECORDING_STATE_FILE"}
STRICT_PREFIXES = ("SEYOND_", "LIDAR_", "SENSOR_", "DATA_", "DEVICE_", "HOST_", "TIME_", "FRAME_",
                   "POINTCLOUD_", "POINT_", "PUBLISH_", "UDP_", "DUAL_", "CONTINUE_", "RECORDING_",
                   "MIN_", "MAX_")

ACCEPTED = {
    "LIDAR_MODEL": f"a Seyond model: {model_list()}",
    "SENSOR_IP": "the sensor's own IPv4 address, for example 172.168.1.10",
    "SENSOR_ID": "a lowercase letter then up to 30 lowercase letters, digits or single '_'",
    "DATA_PORT": f"a UDP port {MIN_PORT}-{MAX_PORT} (default {DEFAULT_DATA_PORT})",
    "DEVICE_PORT": f"the sensor's TCP command port {MIN_PORT}-{MAX_PORT} (default {DEFAULT_DEVICE_PORT})",
    "HOST_IP": "the host's IPv4 address on the sensor network, optionally with /1-/32",
    "FRAME_ID": f"letters, digits and '_', not starting with a digit (default {DEFAULT_FRAME_ID})",
    "POINTCLOUD_TOPIC": f"a ROS topic name (default {DEFAULT_TOPIC})",
    "TIME_MODE": f"auto, host, sensor, gps, ptp or ntp (default {DEFAULT_TIME_MODE})",
    "PUBLISH_SCAN": "0, false, no or off (the Seyond driver publishes no LaserScan)",
    "SEYOND_RUN_DIR": f"an absolute directory path (default {DEFAULT_RUN_DIR})",
    "MIN_RANGE": f"a distance in metres >= 0, below MAX_RANGE (default {DEFAULT_MIN_RANGE})",
    "MAX_RANGE": f"a distance in metres above MIN_RANGE (default {DEFAULT_MAX_RANGE})",
    "RECORDING_FILE": f"the absolute path of a classic pcap file under {RECORDINGS_DIR}",
    "RECORDING_FORMAT": "pcap (with RECORDING_FILE)",
    "RECORDING_LOOP": "1 (loop, the default) or 0 (play once), with RECORDING_FILE",
    "RECORDING_STAMPS": "now (host time with the recorded spacing, the default) or recorded, with "
                        "RECORDING_FILE",
    "RECORDING_METADATA": f"the absolute path of the sensor's angle table under {RECORDINGS_DIR} "
                          "(sensor-tool get-hv-table), with RECORDING_FILE",
    "RECORDING_STATE_FILE": f"the absolute path of a .json file directly under {STATE_DIR}, with "
                            "RECORDING_FILE",
}

_PORT_RE = re.compile(r"[1-9][0-9]{0,4}")
_OCTET = r"(?:25[0-5]|2[0-4][0-9]|1[0-9][0-9]|[1-9]?[0-9])"
_IPV4_RE = re.compile(rf"{_OCTET}\.{_OCTET}\.{_OCTET}\.{_OCTET}")
_PREFIX_RE = re.compile(r"[1-9]|[12][0-9]|3[0-2]")
_SENSOR_ID_RE = re.compile(r"[a-z][a-z0-9_]{0,30}")  # metrolla-edge deployment schema, sensors[].id
_FRAME_RE = re.compile(r"[A-Za-z_][A-Za-z0-9_]{0,63}")
_TOPIC_RE = re.compile(r"/?[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*")
_RUN_DIR_RE = re.compile(r"/[A-Za-z0-9_./-]*")
_RECORDING_RE = re.compile(re.escape(RECORDINGS_DIR) + r"[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*")
_STATE_RE = re.compile(re.escape(STATE_DIR) + r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,122}\.json")
# MIN_RANGE / MAX_RANGE: plain decimal metres, at most 999999.999, at most three decimals
# (millimetres), so the value renders as the same decimal YAML float (never an exponent).
_RANGE_RE = re.compile(r"-?(?:0|[1-9][0-9]{0,5})(?:\.[0-9]{1,3})?")


@dataclass
class Recording:
    file: str
    format: str
    loop: bool
    stamps: str = "now"  # now: host clock, recorded spacing; recorded: the packets' own time
    facts: dict = field(default_factory=dict)  # what the start-up check found in the file
    hv_table: str | None = None  # RECORDING_METADATA: the sensor's angle table (hv_table_file)
    hv_facts: dict = field(default_factory=dict)  # what the start-up check found in the table
    state_file: str | None = None  # RECORDING_STATE_FILE: where the playback state is written


@dataclass
class Settings:
    model: str
    sensor_ip: str | None  # None only with a recording
    sensor_id: str | None
    data_port: int
    device_port: int
    host_ip: str | None
    frame_id: str
    topic: str
    time_mode: str
    run_dir: str
    sources: dict[str, str] = field(default_factory=dict)
    recording: Recording | None = None
    min_range: float = DEFAULT_MIN_RANGE
    max_range: float = DEFAULT_MAX_RANGE

    @property
    def namespace(self) -> str:
        return "/" + self.sensor_id if self.sensor_id else "/"

    @property
    def node_fqn(self) -> str:
        return (self.namespace + "/" + NODE_NAME) if self.sensor_id else "/" + NODE_NAME

    @property
    def config_path(self) -> str:
        return self.run_dir.rstrip("/") + "/config.yaml"


class Refused(Exception):
    def __init__(self, problems: list[str]):
        super().__init__("\n".join(problems))
        self.problems = problems


def shown(value: str) -> str:
    text = value if len(value) <= 64 else value[:61] + "..."
    if text.isprintable() and text.isascii():
        return "'" + text + "'"
    return ascii(text)


def _recording_path(name: str, value: str, problems: list[str], example: str) -> bool:
    """The path rules of RECORDING_FILE and RECORDING_METADATA (the file itself is checked later)."""
    if not _RECORDING_RE.fullmatch(value) or any(part in (".", "..") for part in value.split("/")):
        problems.append(f"{name}={shown(value)} is not a recording path; accepted: an absolute path "
                        f"under {RECORDINGS_DIR} of letters, digits, '_', '.', '-' and '/', without "
                        f"'.' or '..' components, for example {RECORDINGS_DIR}{example}")
        return False
    if len(value) > MAX_RECORDING_PATH:
        problems.append(f"{name}={shown(value)} is {len(value)} characters long; accepted: a path of "
                        f"at most {MAX_RECORDING_PATH} characters (the driver's limit)")
        return False
    return True


def _ipv4(name: str, value: str, problems: list[str], what: str) -> ipaddress.IPv4Address | None:
    if not _IPV4_RE.fullmatch(value):
        problems.append(f"{name}={shown(value)} is not an IPv4 address; accepted: {what} in dotted "
                        "decimal without leading zeros, for example 172.168.1.10")
        return None
    address = ipaddress.IPv4Address(value)
    if address.is_unspecified or address.is_multicast or address.is_reserved or \
            address == ipaddress.IPv4Address("255.255.255.255"):
        problems.append(f"{name}={shown(value)} is not a unicast address; accepted: {what}, not "
                        "0.0.0.0, multicast (224-239.x.x.x), 240.x.x.x and above or broadcast")
        return None
    return address


def _port(name: str, value: str, problems: list[str], default_text: str) -> int | None:
    if not _PORT_RE.fullmatch(value) or not MIN_PORT <= int(value) <= MAX_PORT:
        problems.append(f"{name}={shown(value)} is not a usable port; accepted: a whole number "
                        f"{MIN_PORT}-{MAX_PORT} without leading zeros ({default_text})")
        return None
    return int(value)


def _bool(name: str, value: str, problems: list[str], default_text: str) -> bool | None:
    word = value.lower()
    if word in TRUE_WORDS:
        return True
    if word in FALSE_WORDS:
        return False
    problems.append(f"{name}={shown(value)} is not a boolean; accepted: {', '.join(TRUE_WORDS)} or "
                    f"{', '.join(FALSE_WORDS)}, in any case ({default_text})")
    return None


def _range(name: str, value: str, problems: list[str], default: float) -> float | None:
    """MIN_RANGE / MAX_RANGE: a finite distance in metres, >= 0."""
    accepted = (f"accepted: a distance in metres >= 0 written as a decimal number, at most 999999.999 "
                f"and three decimals, for example 0.4 or 2000.0 (default {default})")
    if not _RANGE_RE.fullmatch(value):
        problems.append(f"{name}={shown(value)} is not a distance in metres; {accepted}")
        return None
    metres = float(value)
    if value.startswith("-"):
        problems.append(f"{name}={shown(value)} is negative; {accepted}")
        return None
    if not math.isfinite(metres):  # cannot happen with _RANGE_RE; kept so the rule is explicit
        problems.append(f"{name}={shown(value)} is not finite; {accepted}")
        return None
    return metres


def parse(env: Mapping[str, str]) -> Settings:
    """Validate the environment. Raises Refused with one line per problem."""
    problems: list[str] = []
    sources: dict[str, str] = {}

    def get(name: str) -> str | None:
        value = env.get(name)
        sources[name] = "default" if value is None else "env"
        return value

    switch = env.get(CONTRACT_SWITCH)
    if switch not in CONTRACT_VERSIONS:
        problems.append(f"{CONTRACT_SWITCH}={shown(switch or '')} is not a contract version this "
                        f"image knows; accepted: {', '.join(CONTRACT_VERSIONS)} (or unset or 0 for "
                        "the legacy entrypoint)")

    for name in REQUIRED + OPTIONAL:  # an empty DUAL_LIDAR means false, as in legacy mode
        if name in env and env[name] == "":
            problems.append(f"{name} is set but empty; accepted: {ACCEPTED[name]}"
                            + ("" if name in REQUIRED else ", or unset it for the default"))
    present = {k: v for k, v in env.items() if k in KNOWN and v != ""}

    # LIDAR_MODEL
    model = None
    if "LIDAR_MODEL" not in env:
        problems.append("LIDAR_MODEL is not set; accepted (any case, optional 'seyond-' prefix, '-' "
                        f"and '_' ignored): {model_list()}")
    elif "LIDAR_MODEL" in present:
        raw = present["LIDAR_MODEL"]
        key = normalise_model(raw)
        if key in REFUSED_MODELS:
            problems.append(f"LIDAR_MODEL={shown(raw)} {REFUSED_MODELS[key]}")
        elif key not in MODELS:
            problems.append(f"LIDAR_MODEL={shown(raw)} is not a Seyond model this image runs; "
                            "accepted (any case, optional 'seyond-' prefix, '-' and '_' ignored): "
                            f"{model_list()}")
        else:
            model = MODELS[key]
    get("LIDAR_MODEL")

    # SENSOR_IP
    sensor = None
    recording_mode = "RECORDING_FILE" in env  # SENSOR_IP is optional then: nothing is contacted
    if "SENSOR_IP" not in env and not recording_mode:
        problems.append("SENSOR_IP is not set; accepted: the sensor's own IPv4 address, for example "
                        "172.168.1.10 (the driver connects to it)")
    elif "SENSOR_IP" in present:
        sensor = _ipv4("SENSOR_IP", present["SENSOR_IP"], problems, "the sensor's own IPv4 address")
    get("SENSOR_IP")

    # SENSOR_ID
    sensor_id = None
    value = get("SENSOR_ID")
    if value:
        if not _SENSOR_ID_RE.fullmatch(value) or "__" in value:
            problems.append(f"SENSOR_ID={shown(value)} is not a sensor id; accepted: 1-31 characters, "
                            "a lowercase letter then lowercase letters, digits or single '_' (it "
                            "becomes the node's ROS namespace)")
        else:
            sensor_id = value

    # DATA_PORT / DEVICE_PORT. The vendor default uses 8010 for both: the UDP port on this host and
    # the sensor's TCP command port are different sockets, so equal values are fine.
    data_port: int | None = DEFAULT_DATA_PORT
    value = get("DATA_PORT")
    if value:
        data_port = _port("DATA_PORT", value, problems, f"the UDP port the sensor sends to, default "
                          f"{DEFAULT_DATA_PORT}")
    device_port = DEFAULT_DEVICE_PORT
    value = get("DEVICE_PORT")
    if value:
        port = _port("DEVICE_PORT", value, problems, f"the sensor's TCP command port, default "
                     f"{DEFAULT_DEVICE_PORT}")
        device_port = port if port is not None else device_port

    # HOST_IP
    host_ip = None
    value = get("HOST_IP")
    if value:
        address, _, prefix = value.partition("/")
        if "/" in value and not _PREFIX_RE.fullmatch(prefix):
            problems.append(f"HOST_IP={shown(value)} has no usable prefix length; accepted: the "
                            "host's IPv4 address on the sensor network, optionally with /1-/32, for "
                            "example 172.168.1.100/24")
        else:
            host = _ipv4("HOST_IP", address, problems,
                         "the host's IPv4 address on the sensor network (optionally with /1-/32)")
            if host is not None:
                host_ip = value
                if sensor is not None and host == sensor:
                    problems.append(f"HOST_IP={shown(value)} is the sensor's own address; accepted: "
                                    "the host's address on the sensor network")
                    host_ip = None
                elif sensor is not None and prefix:
                    network = ipaddress.IPv4Interface(value).network
                    if sensor not in network:
                        problems.append(f"HOST_IP={shown(value)}: the sensor at {sensor} is not in "
                                        f"the host's subnet {network}; accepted: a host address in "
                                        "the sensor's subnet")
                        host_ip = None

    # FRAME_ID
    frame_id = DEFAULT_FRAME_ID
    value = get("FRAME_ID")
    if value:
        if not _FRAME_RE.fullmatch(value):
            problems.append(f"FRAME_ID={shown(value)} is not a frame id; accepted: 1-64 characters, "
                            "letters, digits and '_', not starting with a digit (default "
                            f"{DEFAULT_FRAME_ID})")
        else:
            frame_id = value

    # POINTCLOUD_TOPIC
    topic = DEFAULT_TOPIC
    value = get("POINTCLOUD_TOPIC")
    if value:
        if not _TOPIC_RE.fullmatch(value) or "__" in value or len(value) > 200:
            problems.append(f"POINTCLOUD_TOPIC={shown(value)} is not a ROS topic name; accepted: "
                            "'/'-separated tokens of letters, digits and single '_', each starting "
                            "with a letter, absolute (/x) or relative to the SENSOR_ID namespace "
                            f"(default {DEFAULT_TOPIC})")
        else:
            topic = value

    # TIME_MODE
    time_mode = DEFAULT_TIME_MODE
    value = get("TIME_MODE")
    if value:
        if value.lower() not in TIME_MODES:
            problems.append(f"TIME_MODE={shown(value)} is not a time mode; accepted, any case: "
                            "auto (the default: the sensor's clock once the sensor is synced, else "
                            "this host's clock), host (always this host's clock), sensor (always the "
                            "sensor's clock), or gps, ptp, ntp (the same as sensor; this image does not "
                            "program the sensor's time source)")
        else:
            time_mode = value.lower()

    # PUBLISH_SCAN
    value = get("PUBLISH_SCAN")
    if value:
        flag = _bool("PUBLISH_SCAN", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"PUBLISH_SCAN={shown(value)} is not supported by this image; accepted: "
                            "unset or false. The Seyond driver publishes PointCloud2 only")

    # SEYOND_RUN_DIR
    run_dir = DEFAULT_RUN_DIR
    value = get("SEYOND_RUN_DIR")
    if value:
        if not _RUN_DIR_RE.fullmatch(value) or "/../" in value + "/":
            problems.append(f"SEYOND_RUN_DIR={shown(value)} is not an absolute directory path; "
                            "accepted: an absolute path of letters, digits, '_', '.', '-' and '/' "
                            f"(default {DEFAULT_RUN_DIR})")
        else:
            run_dir = value

    # DUAL_LIDAR
    value = env.get("DUAL_LIDAR")
    if value:
        flag = _bool("DUAL_LIDAR", value, problems, "only a false value is accepted here")
        if flag:
            problems.append(f"DUAL_LIDAR={shown(value)} is not supported with {CONTRACT_SWITCH}; "
                            "accepted: unset or false. Run one container per Seyond sensor (each "
                            "with its own DATA_PORT)")

    # MIN_RANGE / MAX_RANGE: the driver drops points nearer than min_range or farther than
    # max_range (driver_lidar.cc). Live and recording alike.
    min_range: float | None = DEFAULT_MIN_RANGE
    max_range: float | None = DEFAULT_MAX_RANGE
    value = get("MIN_RANGE")
    if value:
        min_range = _range("MIN_RANGE", value, problems, DEFAULT_MIN_RANGE)
    value = get("MAX_RANGE")
    if value:
        max_range = _range("MAX_RANGE", value, problems, DEFAULT_MAX_RANGE)
    if min_range is not None and max_range is not None and min_range >= max_range:
        lo = shown(env["MIN_RANGE"]) if "MIN_RANGE" in env else f"{min_range} (the default)"
        hi = shown(env["MAX_RANGE"]) if "MAX_RANGE" in env else f"{max_range} (the default)"
        problems.append(f"MIN_RANGE {lo} is not below MAX_RANGE {hi}; accepted: MIN_RANGE < "
                        "MAX_RANGE (otherwise the driver drops every point)")

    # RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP: recording playback instead of a sensor.
    recording = None
    rec_file = get("RECORDING_FILE")
    rec_format = get("RECORDING_FORMAT")
    rec_loop = get("RECORDING_LOOP")
    path_ok = False
    if rec_file:
        path_ok = _recording_path("RECORDING_FILE", rec_file, problems, "dock_west.pcap")
    fmt = None
    if rec_format and not recording_mode:
        problems.append(f"RECORDING_FORMAT={shown(rec_format)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_format:
        word = rec_format.lower()
        if word == "pcapng":
            problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not supported: the driver reads "
                            "classic pcap only; accepted: pcap. Convert on the host: editcap -F pcap "
                            "IN.pcapng OUT.pcap")
        elif word not in RECORDING_FORMATS:
            problems.append(f"RECORDING_FORMAT={shown(rec_format)} is not a recording format this "
                            "image reads; accepted: pcap (classic pcap; convert pcapng on the host "
                            "with editcap -F pcap)")
        else:
            fmt = word
    elif rec_file:
        problems.append("RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap")
    loop = True
    if rec_loop and not recording_mode:
        problems.append(f"RECORDING_LOOP={shown(rec_loop)} is set without RECORDING_FILE; accepted: "
                        "unset, or together with RECORDING_FILE")
    elif rec_loop:
        if rec_loop not in ("0", "1"):
            problems.append(f"RECORDING_LOOP={shown(rec_loop)} is not 1 or 0; accepted: 1 (play the "
                            "file in a loop, the default) or 0 (play it once)")
        else:
            loop = rec_loop == "1"
    stamps = "now"
    rec_stamps = get("RECORDING_STAMPS")
    if rec_stamps and not recording_mode:
        problems.append(f"RECORDING_STAMPS={shown(rec_stamps)} is set without RECORDING_FILE; accepted: "
                        "unset, or together with RECORDING_FILE")
    elif rec_stamps:
        if rec_stamps.lower() not in ("now", "recorded"):
            problems.append(f"RECORDING_STAMPS={shown(rec_stamps)} is not now or recorded; accepted: now "
                            "(clouds stamped with the host clock, keeping the recorded spacing; never "
                            "back in time at a loop; the default) or recorded (the packets' own time)")
        else:
            stamps = rec_stamps.lower()
    # RECORDING_METADATA: the sensor's angle table, which compact (sphere) data needs.
    rec_table = get("RECORDING_METADATA")
    table_facts = None
    if rec_table and not recording_mode:
        problems.append(f"RECORDING_METADATA={shown(rec_table)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_table and _recording_path("RECORDING_METADATA", rec_table, problems, "dock_west.hvtable"):
        found, table_facts = inspect_hv_table(rec_table)
        problems += found
        table_facts = None if found else table_facts
    # RECORDING_STATE_FILE: where the driver writes the playback state (the Hesai image's rule).
    rec_state = get("RECORDING_STATE_FILE")
    if rec_state and not recording_mode:
        problems.append(f"RECORDING_STATE_FILE={shown(rec_state)} is set without RECORDING_FILE; "
                        "accepted: unset, or together with RECORDING_FILE")
    elif rec_state and not _STATE_RE.fullmatch(rec_state):
        problems.append(f"RECORDING_STATE_FILE={shown(rec_state)} is not a state file path this image "
                        f"writes; accepted: {STATE_DIR}<name>.json, the name of letters, digits, '_', "
                        f"'.' and '-' (no directories), for example {STATE_DIR}dock_west.json")
        rec_state = None
    if path_ok and fmt:
        recording = Recording(file=rec_file, format=fmt, loop=loop, stamps=stamps,
                              state_file=rec_state or None)
        if data_port is not None:
            found, facts = inspect_recording(rec_file, data_port)
            problems += found
            recording.facts = facts
            if not found:
                problems += compact_needs_table(rec_file, facts, rec_table, table_facts)
        if rec_table and table_facts is not None:
            recording.hv_table, recording.hv_facts = rec_table, table_facts

    # Unknown variables under this image's prefixes.
    for name in sorted(env):
        if name in KNOWN or not name.startswith(STRICT_PREFIXES):
            continue
        close = [ALIASES[name]] if name in ALIASES else difflib.get_close_matches(name, KNOWN, n=1,
                                                                                    cutoff=0.6)
        hint = f" (did you mean {close[0]}?)" if close else ""
        problems.append(f"{name} is not a variable this image knows{hint}; accepted: "
                        f"{', '.join(n for n in KNOWN if n not in NOT_HERE)}")

    if problems:
        raise Refused(problems)
    assert model is not None and data_port is not None and (sensor is not None or recording)
    assert min_range is not None and max_range is not None
    return Settings(model=model, sensor_ip=str(sensor) if sensor else None, sensor_id=sensor_id,
                    data_port=data_port, device_port=device_port, host_ip=host_ip,
                    frame_id=frame_id, topic=topic, time_mode=time_mode, run_dir=run_dir,
                    sources=sources, recording=recording, min_range=min_range, max_range=max_range)


# --------------------------------------------------------------------------------------------
# The recording, checked before the driver starts. The SDK's reader (seyond_sdk/src/sdk_client/
# stage_client_read_pcap.cpp, PcapInput) fread()s a 24-byte classic pcap header in host byte order
# (little-endian on amd64 and arm64) without looking at the magic, then 16-byte records into a
# 65536-byte buffer, and keeps IPv4/UDP datagrams whose destination port is udp_port (driver_lidar.cc
# sets data, status and message port all to udp_port). Whatever it cannot read it skips or misreads
# silently, and a file it cannot open makes it retry at once, forever. So everything it would
# misread is refused here, by name.
# --------------------------------------------------------------------------------------------

MAGICS = {
    b"\xd4\xc3\xb2\xa1": ("ok", "microsecond"),
    # The SDK never reads the records' timestamps (it paces by the packets' own ts_start_us), so
    # nanosecond resolution reads the same.
    b"\x4d\x3c\xb2\xa1": ("ok", "nanosecond"),
    b"\xa1\xb2\xc3\xd4": ("big-endian", "microsecond"),
    b"\xa1\xb2\x3c\x4d": ("big-endian", "nanosecond"),
    b"\x0a\x0d\x0d\x0a": ("pcapng", ""),
    # Kuznetzov's modified pcap: 24-byte records, which the SDK would read as 16-byte ones.
    b"\x34\xcd\xb2\xa1": ("modified", ""),
    b"\xa1\xb2\xcd\x34": ("modified", ""),
}


def _fs_path(path: str) -> str:
    return RECORDINGS_FS_ROOT.rstrip("/") + "/" + path[len(RECORDINGS_DIR):]


def _ip_offset(linktype: int, frame: bytes) -> int | None:
    """Where read_next_packet_ finds the IPv4 header, or None where it skips the frame."""
    if linktype == 1:
        if len(frame) < 14:
            return None
        ether_type = struct.unpack_from("!H", frame, 12)[0]
        if ether_type == 0x8100:  # one VLAN tag; the SDK reads the inner type 2 bytes further on
            if len(frame) < 18 or struct.unpack_from("!H", frame, 16)[0] != 0x0800:
                return None
            return 18
        return 14 if ether_type == 0x0800 else None
    if len(frame) < 16:  # DLT_LINUX_SLL: only ARPHRD_ETHER carrying IPv4
        return None
    hatype, protocol = struct.unpack_from("!H", frame, 2)[0], struct.unpack_from("!H", frame, 14)[0]
    return 16 if hatype == 1 and protocol == 0x0800 else None


def _open_checked(name: str, path: str, what: str):
    """(problem or None, open binary handle, os.stat_result) for a file under RECORDINGS_DIR: it
    exists, is no link out of the directory, is a regular file and can be read."""
    fs_path = _fs_path(path)
    root = os.path.realpath(RECORDINGS_FS_ROOT)
    real = os.path.realpath(fs_path)
    if not os.path.lexists(fs_path):
        return (f"{name} does not exist; accepted: {what} mounted at {RECORDINGS_DIR} (for "
                "example a read-only bind mount of the host's recordings directory)"), None, None
    if not real.startswith(root.rstrip("/") + "/"):
        return f"{name} is a link out of {RECORDINGS_DIR}; accepted: a file inside it", None, None
    try:
        info = os.stat(real)
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user"), None, None
    if not stat.S_ISREG(info.st_mode):
        return f"{name} is not a regular file; accepted: {what}", None, None
    try:
        handle = open(real, "rb")
    except OSError as exc:
        return (f"{name} cannot be read ({exc.strerror}) as uid {os.getuid()}; accepted: a regular "
                "file readable by the driver's user (for example mode 0644)"), None, None
    return None, handle, info


def inspect_recording(path: str, data_port: int, limit: int = SCAN_BYTES) -> tuple[list[str], dict]:
    """Problems with the recording at path (one line each, naming RECORDING_FILE), and what the
    check found. Reads the header and records up to `limit` bytes into the file."""
    name = f"RECORDING_FILE={shown(path)}"
    problem, handle, info = _open_checked(name, path, "a pcap file")
    if problem:
        return [problem], {}
    types: Counter[int] = Counter()
    with handle:
        header = handle.read(PCAP_HEADER.size)
        kind, resolution = MAGICS.get(header[:4], ("unknown", ""))
        if kind == "pcapng":
            return [f"{name} is a pcapng file; the driver reads classic pcap only. Convert on the "
                    "host: editcap -F pcap IN.pcapng OUT.pcap"], {}
        if len(header) < PCAP_HEADER.size and kind != "unknown":
            return [f"{name} is shorter than a pcap header ({len(header)} of {PCAP_HEADER.size} "
                    "bytes); accepted: a whole classic pcap file"], {}
        if kind == "unknown":
            return [f"{name} is not a pcap file (it starts {header[:4].hex(' ') or 'empty'}); "
                    "accepted: a classic pcap file (magic d4 c3 b2 a1 or 4d 3c b2 a1)"], {}
        if kind == "big-endian":
            return [f"{name} is a big-endian pcap file; the driver reads the header and record "
                    "lengths in little-endian order and would misread it. Rewrite it on the host: "
                    "editcap -F pcap IN OUT (writes this machine's byte order)"], {}
        if kind == "modified":
            return [f"{name} is a modified (Kuznetzov) pcap file, whose records the driver would "
                    "misread; accepted: classic pcap. Rewrite it on the host: editcap -F pcap IN OUT"], {}
        linktype = PCAP_HEADER.unpack(header)[6]
        if linktype not in LINKTYPES:
            return [f"{name} has link type {linktype}; the driver reads only Ethernet (1) and Linux "
                    "cooked capture (113) recordings; record on the sensor's Ethernet interface "
                    "(tcpdump -i <interface>, not -i any on newer tcpdump, which writes type 276)"], {}
        ports: Counter[int] = Counter()
        packets = scanned = udp = to_data = truncated = 0
        oversize = None
        while scanned < limit:
            record = handle.read(PCAP_RECORD.size)
            if len(record) < PCAP_RECORD.size:
                break
            _, caplen, _ = PCAP_RECORD.unpack(record)
            if caplen > SDK_MAX_CAPLEN:
                oversize = (packets + 1, caplen)
                break
            frame = handle.read(caplen)
            scanned += PCAP_RECORD.size + caplen
            if len(frame) < caplen:
                break  # the SDK stops at a cut-off last record too
            packets += 1
            ip = _ip_offset(linktype, frame)
            if ip is None or len(frame) < ip + 20:
                continue
            if frame[ip] >> 4 != 4 or frame[ip + 9] != 17:
                continue
            udp += 1
            ihl = (frame[ip] & 0x0F) * 4
            frag_off = struct.unpack_from("!H", frame, ip + 6)[0]
            if frag_off & 0x1FFF or len(frame) < ip + ihl + 4:
                continue  # a later fragment: the SDK checks no port on it
            port = struct.unpack_from("!H", frame, ip + ihl + 2)[0]
            ports[port] += 1
            if port == data_port:
                to_data += 1
                if len(frame) < ip + struct.unpack_from("!H", frame, ip + 2)[0]:
                    truncated += 1
                payload = ip + ihl + 8  # a first fragment holds the packet's header
                if frame[payload:payload + 2] == DATA_MAGIC and len(frame) > payload + 38:
                    types[frame[payload + 38]] += 1
    whole = scanned + PCAP_HEADER.size >= info.st_size
    where = "" if whole else f" in its first {scanned // (1024 * 1024)} MiB"
    facts = {"linktype": f"{linktype} ({LINKTYPES[linktype]})", "timestamps": resolution,
             "scanned_packets": packets, "scanned_whole_file": whole,
             "udp_packets_to_data_port": to_data, **data_type(types)}
    if oversize:
        return [f"{name}: record {oversize[0]} is {oversize[1]} bytes long; the driver's reader holds "
                f"at most {SDK_MAX_CAPLEN} bytes per record (a capture with a larger snap length "
                "than any UDP datagram, or a damaged file)"], facts
    if to_data == 0:
        common = ", ".join(f"{p} ({n} packets)" for p, n in ports.most_common(5))
        held = f"the UDP destination ports it holds: {common}" if ports else \
            "it holds no UDP/IPv4 packets at all"
        return [f"{name} has no UDP/IPv4 packet to DATA_PORT {data_port}{where} ({packets} packets "
                f"read); {held}. Accepted: set DATA_PORT to the port the sensor sent its data to"], facts
    if truncated:
        return [f"{name}: {truncated} of {to_data} packets to DATA_PORT {data_port}{where} were "
                "captured cut short (snap length below the packet size); the driver would read past "
                "them. Record with tcpdump -s 0"], facts
    return [], facts


def data_type(types: Counter) -> dict:
    """What the data packets to DATA_PORT are: compact sphere (needs the angle table), sphere, xyz,
    or None when none of them is a point-cloud packet the driver converts."""
    counts = {kind: sum(n for t, n in types.items() if t in table)
              for kind, table in (("compact sphere", COMPACT_TYPES), ("sphere", SPHERE_TYPES),
                                  ("xyz", XYZ_TYPES))}
    kind = next((k for k, n in counts.items() if n), None)
    return {"data_type": kind, "packet_types": {str(t): n for t, n in sorted(types.items())}}


# --------------------------------------------------------------------------------------------
# The sensor's angle table (RECORDING_METADATA, rendered as hv_table_file). A compact packet's blocks
# carry a polygon angle and a scan line, and the SDK takes each point's angles from this table
# (inno_lidar_packet_utils.h get_block_full_angles). A live driver fetches it once over HTTP,
# GET /command/?get_anglehv_table on TCP 8010 (lidar_client_communication.cpp get_anglehv_table);
# the reply body is one InnoDataPacket of an angle-table type, and sensor-tool get-hv-table saves
# it as it is. driver_lidar.cc reads hv_table_file into anglehv_table_ as raw bytes, without a check,
# and inno_lidar_convert_to_xyz_pointcloud2 reads the table at payload + 10 (InnoAngleHVTable:
# version 2 B, id 8 B, then AngleHV table[...]). So the file is checked here as the SDK checks a
# table packet (inno_lidar_packet_utils.cpp check_data_packet: CRC32C of the common header) and for
# what the converter reads. The same function is in docker/sensor_tool.py (a test keeps them equal).
# --------------------------------------------------------------------------------------------

HV_TABLE_HEADER = 70  # sizeof(InnoDataPacket)
HV_TABLE_MAX = 2000000  # kInnoAngleHVTableMaxSize: the SDK's buffer for a table
# Table packet type (CHECK_ANGLEHV_TABLE_DATA) -> (the sensor, the payload struct's size, the compact
# type it serves). Payload: version 2 + id 8 + AngleHV (4 B) [facets 4][kPolygonTableSize 65][sets]
# [receivers 8] + reserved 512 (Hummingbird: AngleHV [192][256]).
HV_TABLE_TYPES = {100: ("Robin-W", 10 + 4 * 65 * 6 * 8 * 4 + 512, 13),
                  101: ("Robin-ELITE", 10 + 4 * 65 * 12 * 8 * 4 + 512, 16),
                  103: ("Hummingbird", 10 + 192 * 256 * 4 + 512, 22),
                  104: ("Robin-E2X", 10 + 4 * 65 * 24 * 8 * 4 + 512, 19),
                  105: ("Robin-E2", 10 + 4 * 65 * 48 * 8 * 4 + 512, 25)}
_CRC32C_TABLE: list[int] = []


def check_hv_table(data: bytes):
    """(None, facts) when `data` is an angle table as the sensor sends it and the SDK reads it, else
    (what is wrong, facts). The rules, by byte offset (little-endian): 0-1 magic 0x176A; 10-13 the
    packet's size, equal to the file's; 38 the packet type, an angle table (100 Robin-W, 101
    Robin-ELITE, 103 Hummingbird, 104 Robin-E2X, 105 Robin-E2); the size at least 70 + that
    model's table and at most 2000000; 6-9 the CRC32C (Castagnoli, start and final xor 0xffffffff)
    of bytes 0-5 and 10 to the end."""
    facts = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
    if len(data) < HV_TABLE_HEADER:
        return f"is {len(data)} bytes, shorter than the {HV_TABLE_HEADER}-byte header of an angle table", facts
    if data[0:2] != b"\x6a\x17":
        return (f"is not an angle table: it starts {data[0:2].hex(' ')}, not the SDK's packet magic "
                "6a 17 (0x176A)"), facts
    size, kind = struct.unpack_from("<I", data, 10)[0], data[38]
    facts.update(type=kind, version=f"{data[70]}.{data[71]}" if len(data) >= 72 else None)
    if kind not in HV_TABLE_TYPES:
        return (f"is a packet of type {kind}, not an angle table (types: "
                + ", ".join(f"{t} {m}" for t, (m, _, _) in HV_TABLE_TYPES.items()) + ")"), facts
    model, payload, _ = HV_TABLE_TYPES[kind]
    facts["model"] = model
    if size != len(data):
        return f"says it is {size} bytes long and is {len(data)} bytes (cut short or padded)", facts
    if not HV_TABLE_HEADER + payload <= size <= HV_TABLE_MAX:
        return (f"is {size} bytes; a {model} angle table (type {kind}) is at least "
                f"{HV_TABLE_HEADER + payload} and at most {HV_TABLE_MAX} bytes"), facts
    if not _CRC32C_TABLE:
        for i in range(256):
            c = i
            for _ in range(8):
                c = (c >> 1) ^ 0x82F63B78 if c & 1 else c >> 1
            _CRC32C_TABLE.append(c)
    crc = 0xFFFFFFFF
    for chunk in (data[0:6], memoryview(data)[10:size]):
        for b in chunk:
            crc = _CRC32C_TABLE[(crc ^ b) & 0xFF] ^ (crc >> 8)
    if crc ^ 0xFFFFFFFF != struct.unpack_from("<I", data, 6)[0]:
        return "fails its checksum (CRC32C of the packet): damaged, or not the bytes the sensor sent", facts
    return None, facts


def inspect_hv_table(path: str) -> tuple[list[str], dict]:
    """Problems with the angle table at path (one line, naming RECORDING_METADATA) and its facts."""
    name = f"RECORDING_METADATA={shown(path)}"
    problem, handle, _ = _open_checked(name, path, "the sensor's angle table (sensor-tool get-hv-table)")
    if problem:
        return [problem], {}
    with handle:
        data = handle.read(HV_TABLE_MAX + 1)
    problem, facts = check_hv_table(data)
    if problem:
        return [f"{name} {problem}; accepted: the file sensor-tool get-hv-table saves from the sensor "
                "that made the recording"], facts
    return [], facts


def compact_needs_table(rec_file: str, facts: dict, table: str | None, table_facts: dict | None) -> list[str]:
    """Compact (sphere) data needs the sensor's angle table, of the recording's model."""
    if facts.get("data_type") != "compact sphere":
        return []
    counts = {int(t): n for t, n in facts["packet_types"].items() if int(t) in COMPACT_TYPES}
    kind = max(counts, key=lambda t: counts[t])
    if not table:
        return [f"RECORDING_FILE={shown(rec_file)} is compact (sphere) data ({counts[kind]} {COMPACT_TYPES[kind]} "
                f"compact packets, type {kind}), which needs the sensor's angle table: RECORDING_METADATA=<file "
                f"saved with sensor-tool get-hv-table> (under {RECORDINGS_DIR}, from the sensor that made the "
                "recording)"]
    if table_facts is None:
        return []  # the table itself was refused
    wanted = next(t for t, (_, _, serves) in HV_TABLE_TYPES.items() if serves == kind)
    if table_facts["type"] != wanted:
        return [f"RECORDING_METADATA={shown(table)} is a {table_facts['model']} angle table (type "
                f"{table_facts['type']}), and RECORDING_FILE holds {COMPACT_TYPES[kind]} compact data (type "
                f"{kind}), which needs a {HV_TABLE_TYPES[wanted][0]} table (type {wanted}); accepted: the "
                "table of the sensor that made the recording"]
    return []


# --------------------------------------------------------------------------------------------
# Rendering: the vendor's config.yaml keys in the vendor's order, vendor values except the ones the
# environment sets and three fixed choices (marked).
# --------------------------------------------------------------------------------------------

ENV_SET = object()

COMMON_PARAMS: list[tuple[str, object]] = [
    ("log_level", "info"), ("fusion_enable", False), ("fusion_topic", "/iv_points_fusion"),
    ("fusion_time_window", 50), ("fusion_buffer_size", 10),
]

LIDAR_PARAMS: list[tuple[str, object]] = [
    ("replay_rosbag", False), ("packet_mode", False), ("aggregate_num", 20),
    ("frame_id", ENV_SET), ("packet_topic", "iv_packets"),  # relative (vendor: /iv_packets)
    ("frame_topic", ENV_SET),
    ("lidar_name", ENV_SET), ("lidar_ip", ENV_SET), ("port", ENV_SET), ("udp_port", ENV_SET),
    ("reflectance_mode", True), ("multiple_return", 1), ("enable_falcon_ring", False),
    ("enable_imu_msg", False),
    ("continue_live", True),  # fixed: false means one connection attempt, then a deaf node
    ("inno_pc_file", ""), ("pcap_file", ""), ("hv_table_file", ""), ("packet_rate", 10000),
    ("file_rewind", 0),
    ("max_range", ENV_SET), ("min_range", ENV_SET), ("coordinate_mode", 3),
    ("transform_enable", False), ("x", 0.0), ("y", 0.0), ("z", 0.0), ("pitch", 0.0), ("yaw", 0.0),
    ("roll", 0.0), ("transform_matrix", ""),
]


def lidar_parameters(s: Settings) -> list[tuple[str, object]]:
    from_env = {
        "frame_id": s.frame_id,
        "frame_topic": s.topic,
        "lidar_name": s.sensor_id or "seyond",
        # In recording mode lidar_ip is only copied into the pcap reader's parameters and never
        # used (PcapInput does not filter by source and opens no connection); "" when unset.
        "lidar_ip": s.sensor_ip or "",
        "port": s.device_port,
        # >= 0 selects UDP data (driver_lidar.cc); never TCP data. With a recording it is the
        # destination port the pcap reader keeps (pcap playback refuses udp_port < 0).
        "udp_port": s.data_port,
        # MIN_RANGE / MAX_RANGE (defaults: the vendor config.yaml values 0.1 and 2000.0).
        "max_range": s.max_range,
        "min_range": s.min_range,
    }
    if s.recording:
        # pcap_file selects PcapInput (driver_lidar.cc setup_lidar): no LidarClientCommunication,
        # so no HTTP or TCP to a sensor and no UDP socket. packet_rate 10000 = 1.0x, paced by the
        # packets' own timestamps; file_rewind -1 = loop for ever, 0 = play once.
        from_env["pcap_file"] = s.recording.file
        from_env["file_rewind"] = -1 if s.recording.loop else 0
        if s.recording.hv_table:
            # DriverLidar's constructor reads the file into anglehv_table_ (driver_lidar.cc), so the
            # driver never asks for the table (which a recording cannot answer).
            from_env["hv_table_file"] = s.recording.hv_table
    params = [(k, from_env[k] if v is ENV_SET or k in from_env else v) for k, v in LIDAR_PARAMS]
    if not s.recording:
        # Metrolla key (driver_lidar.cc frame_stamp_us, time_source.hpp): the clouds' time source for a
        # live sensor. A recording keeps its recorded time (stamp_host_time below decides).
        params.append(("time_source", TIME_SOURCES[s.time_mode]))
    if s.recording:
        # Metrolla key (driver_lidar.h, ros2_driver_adapter.hpp frameStampNs), only in recording
        # mode so a live render stays the vendor's keys: true = host-clock stamps with the recorded
        # spacing, re-anchored at each loop.
        params.append(("stamp_host_time", s.recording.stamps == "now"))
        if s.recording.state_file:
            # Metrolla key (driver_lidar.cc, recording_state.hpp): the driver writes the playback
            # state there (playing/ended, loops_done). Rendered only when set.
            params.append(("recording_state_file", s.recording.state_file))
    return params


def yaml_scalar(value: object) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        text = repr(value)
        return text if ("." in text or "e" in text) else text + ".0"
    if isinstance(value, str):
        return json.dumps(value)  # a JSON string is a YAML double-quoted scalar
    raise TypeError(f"cannot render {value!r}")


def time_mode_line(s: Settings) -> str:
    if s.recording:
        return (f"# TIME_MODE {s.time_mode}: not used for a recording (RECORDING_STAMPS decides the "
                "clouds' stamps).")
    return f"# TIME_MODE {s.time_mode}: " + {
        "auto": "the sensor's clock while its packets say it is synced (PTP, NTP or GPS locked), "
                "else this host's clock at each frame's first packet; never back in time at a change.",
        "host": "this host's clock at each frame's first packet.",
    }.get(s.time_mode, "the sensor's own clock, as the vendor driver (an unsynced sensor stamps from "
                       "1970); the sensor must be synchronised that way, this image does not program it.")


def render(s: Settings) -> str:
    lines = [
        f"# Rendered from the environment by the {PROG} image ({CONTRACT_SWITCH}=1); do not edit.",
        f"# LIDAR_MODEL {s.model}: the SDK identifies the sensor from its packets.",
        time_mode_line(s),
    ]
    if s.host_ip:
        lines.append(f"# HOST_IP {s.host_ip}: checked against SENSOR_IP; the driver does not use it")
    if s.sources.get("MIN_RANGE") == "env" or s.sources.get("MAX_RANGE") == "env":
        lines.append(f"# MIN_RANGE {s.min_range}, MAX_RANGE {s.max_range}: points nearer or farther "
                     "(metres) are dropped.")
    if s.recording:
        stamps = ("stamped with this host's clock, keeping the recorded spacing" if s.recording.stamps == "now"
                  else "stamped with the recorded time")
        lines.append(f"# RECORDING_FILE {s.recording.file} ({s.recording.format}, "
                     f"{'in a loop' if s.recording.loop else 'once'}): played instead of a sensor; "
                     f"no sensor is contacted, the clouds are {stamps}.")
        if s.recording.hv_table:
            lines.append(f"# RECORDING_METADATA {s.recording.hv_table}: the sensor's angle table "
                         f"({s.recording.hv_facts['model']}, type {s.recording.hv_facts['type']}) for its "
                         "compact data.")
        if s.recording.state_file:
            lines.append(f"# RECORDING_STATE_FILE {s.recording.state_file}: playback state (playing/"
                         "ended, loops_done) written there.")
    lines.append("common:")
    for name, value in COMMON_PARAMS:
        lines.append(f"  {name}: {yaml_scalar(value)}")
    lines.append("lidars:")
    lines.append("  - lidar:")
    for name, value in lidar_parameters(s):
        lines.append(f"      {name}: {yaml_scalar(value)}")
    return "\n".join(lines) + "\n"


def node_argv(s: Settings) -> list[str]:
    argv = [DRIVER_NODE, "--ros-args"]
    if s.sensor_id:
        argv += ["-r", f"__ns:={s.namespace}"]
    argv += ["-p", f"config_path:={s.config_path}"]
    return argv


def describe(s: Settings) -> dict:
    return {
        "model": s.model,
        "node": s.node_fqn,
        "config_path": s.config_path,
        "common": dict(COMMON_PARAMS),
        "lidar": dict(lidar_parameters(s)),
        "time_mode": s.time_mode,
        "host_ip": s.host_ip,
        "min_range": s.min_range,
        "max_range": s.max_range,
        "recording": None if not s.recording else {
            "file": s.recording.file, "format": s.recording.format, "loop": s.recording.loop,
            "stamps": s.recording.stamps, "state_file": s.recording.state_file, **s.recording.facts,
            "hv_table": None if not s.recording.hv_table else {
                "file": s.recording.hv_table, **s.recording.hv_facts}},
        "argv": node_argv(s),
        "sources": dict(sorted(s.sources.items())),
    }


# --------------------------------------------------------------------------------------------
# Command line.
# --------------------------------------------------------------------------------------------


def refuse(problems: list[str], as_json: bool = False) -> int:
    if as_json:
        print(json.dumps({"refused": problems}, indent=2))
    for problem in problems:
        print(f"{PROG}: refusing to start: {problem}", file=sys.stderr)
    return EXIT_REFUSED


def write_config(s: Settings, text: str) -> None:
    os.makedirs(s.run_dir, mode=0o700, exist_ok=True)
    tmp = s.config_path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(text)
    os.replace(tmp, s.config_path)


def rfc3339(when: float) -> str:
    """UTC, whole seconds: 2026-12-04T23:10:05Z (the driver writes the same form)."""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(when))


def write_state(path: str, doc: dict) -> None:
    """Write the playback state atomically: a temporary file in the same directory, then rename,
    so a reader sees the old or the new file, never a part. The driver (C++) does the same."""
    fs_path = STATE_FS_ROOT.rstrip("/") + "/" + path[len(STATE_DIR):]
    directory = os.path.dirname(fs_path)
    fd, tmp = tempfile.mkstemp(prefix="." + os.path.basename(fs_path) + ".", suffix=".tmp", dir=directory)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            handle.write(json.dumps(doc) + "\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.chmod(tmp, 0o644)
        os.replace(tmp, fs_path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def exec_env(env: Mapping[str, str]) -> dict[str, str]:
    out = dict(env)
    out.setdefault("ROS_HOME", DEFAULT_ROS_HOME)
    out.setdefault("ROS_LOG_DIR", out["ROS_HOME"].rstrip("/") + "/log")
    return out


def cmd_run(env: Mapping[str, str]) -> int:
    try:
        s = parse(env)
    except Refused as exc:
        return refuse(exc.problems)
    text = render(s)
    child_env = exec_env(env)
    if s.recording and s.recording.state_file:
        # The first state, before the driver starts; the driver keeps started_at.
        started = rfc3339(time.time())
        try:
            write_state(s.recording.state_file, {"state": "playing", "loops_done": 0,
                                                 "started_at": started})
        except OSError as exc:
            return refuse([f"RECORDING_STATE_FILE={shown(s.recording.state_file)} cannot be written "
                           f"({exc.strerror}) as uid {os.getuid()}; accepted: a writable directory "
                           f"mounted at {STATE_DIR} (for example a tmpfs or a volume)"])
        child_env[STARTED_AT_ENV] = started
    try:
        write_config(s, text)
        os.makedirs(child_env["ROS_LOG_DIR"], exist_ok=True)
    except OSError as exc:
        return refuse([f"cannot write {exc.filename or s.run_dir} ({exc.strerror}) as uid "
                       f"{os.getuid()}; accepted: a writable /tmp, for example docker run "
                       "--tmpfs /tmp or compose 'tmpfs: [/tmp]' with a read-only root filesystem "
                       "(or point SEYOND_RUN_DIR and ROS_LOG_DIR at a writable volume)"])
    if s.recording:
        source = (f"recording {s.recording.file} ({s.recording.format}, "
                  f"{'loop' if s.recording.loop else 'once'}), data port {s.data_port}, no sensor "
                  "contacted")
    else:
        source = f"at {s.sensor_ip}, data port {s.data_port}, command port {s.device_port}"
    print(f"{PROG}: Seyond {s.model} {source}, node {s.node_fqn}, topic {s.topic}, configuration "
          f"{s.config_path}", file=sys.stderr, flush=True)
    argv = node_argv(s)
    try:
        os.execve(argv[0], argv, child_env)
    except OSError as exc:
        print(f"{PROG}: cannot start the driver {argv[0]}: {exc.strerror} (a broken image)",
              file=sys.stderr)
    return EXIT_REFUSED


def cmd_check(env: Mapping[str, str], as_json: bool) -> int:
    try:
        s = parse(env)
    except Refused as exc:
        return refuse(exc.problems, as_json)
    if as_json:
        out = describe(s)
        out["config_yaml"] = render(s)
        print(json.dumps(out, indent=2))
    else:
        sys.stdout.write(render(s))
        print("# exec: " + " ".join(node_argv(s)))
    return EXIT_OK


def cmd_selfcheck(node: str | None = None) -> int:
    problems = []
    try:
        render(parse({CONTRACT_SWITCH: "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}))
    except Refused as exc:
        problems += exc.problems
    node = node or DRIVER_NODE
    if not os.access(node, os.X_OK):
        problems.append(f"driver binary missing or not executable: {node}")
    elif os.stat(node).st_mode & 0o005 != 0o005:
        # The contract runs as any uid (97000 in the product).
        problems.append(f"driver binary not readable and executable by every uid: {node}")
    for p in problems:
        print(f"{PROG}: selfcheck FAILED: {p}", file=sys.stderr)
    if not problems:
        print(f"{PROG}: selfcheck: renders, {node} present")
    return EXIT_REFUSED if problems else EXIT_OK


# The image's default command (legacy). With the contract switched on it means "run".
LEGACY_DEFAULT_CMD = ["ros2", "launch", "seyond", "start_with_config.py"]
USAGE = f"usage: {PROG} [run | check [--json] | selfcheck]  (with {CONTRACT_SWITCH}=1; see AGENTS.md)"


def main(argv: list[str], env: Mapping[str, str]) -> int:
    if not argv or argv == ["run"] or argv == LEGACY_DEFAULT_CMD:
        return cmd_run(env)
    if argv[0] == "check" and argv[1:] in ([], ["--json"]):
        return cmd_check(env, argv[1:] == ["--json"])
    if argv == ["selfcheck"]:
        return cmd_selfcheck()
    if argv[0] in ("-h", "--help", "help"):
        print(USAGE)
        return EXIT_OK
    print(f"{PROG}: refusing to start: unknown command {shown(' '.join(argv))} with "
          f"{CONTRACT_SWITCH}=1; accepted: run (the default), check, check --json. The contract "
          "renders the configuration from the environment; to run something else, unset "
          f"{CONTRACT_SWITCH} or override the entrypoint", file=sys.stderr)
    return EXIT_USAGE


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:], os.environ))
