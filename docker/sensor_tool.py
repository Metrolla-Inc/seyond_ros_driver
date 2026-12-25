#!/usr/bin/python3 -I
"""sensor-tool for Seyond lidars: reads a sensor's own settings and sets them. Interface version 1.

    sensor-tool probe    --ip A [--model M] [--timeout S] [--driver-stopped]
    sensor-tool get-net  --ip A [--model M] [--timeout S] --driver-stopped
    sensor-tool set-net  --ip A --new-ip B --netmask M --gateway G [--no-reboot] [--dry-run] [--verify-timeout S] --driver-stopped
    sensor-tool set-dest --ip A --dest-ip H --data-port P [--dry-run] [--verify-timeout S] --driver-stopped
    sensor-tool set-ptp  --ip A --transport L2|UDPv4 --domain N --delay-mechanism E2E|P2P --timescale UTC|TAI
                         [--profile 1588v2] [--clock-source ptp] [--dry-run] [--verify-timeout S] --driver-stopped
    sensor-tool set-time --ip A --source host|ntp|ptp [--ntp-server B] [--dry-run] [--verify-timeout S] --driver-stopped
    sensor-tool get-hv-table --ip A --out FILE [--model M] [--timeout S]

It prints exactly one JSON object, also for a usage error, and exits 0 (reported, set, unchanged),
2 (changes: a dry run that would change the sensor), 1 (refused, failed, no-answer), 3 (unsupported)
or 5 (unverified: a change was sent and the sensor did not answer with the new values in time).
Standard library only. The interface and the job around it (metrolla-hostd's `sensor.program`) are
in metrolla-edge, docs/sensor-program.md.

Run against a real Robin E1X (firmware robine-lite-release-1027, 9 Dec 2026, Metrolla's 2.3.3 sensor
certification): probe, get-net, set-net (to a new address and back, each with the restart) and
set-ptp (time_stamping, then put back by hand); everything read back equal to the first read. The
commands were also tried by hand on a Robin-W and a Falcon K on 2 Dec 2026 (said below where it matters). Every fact has its source; what a
source does not say is marked "not known" and is read back, never assumed.

Two channels. Paths are from this repository's root; SDK = src/seyond_lidar_ros/src/seyond_sdk
(the vendor's SDK, a submodule, at 73a24e9).

- **HTTP, TCP 8010**: `GET /command/?get_<name>`, the answer is the body (SDK
  src/sdk_client/lidar_client_communication.cpp:59-98, `send_get_command_`; port 8010:
  SDK apps/example/demo.cpp:54). Read here: `get_sn` (:166-168), `get_model` (:170-172),
  `get_fw_version` (:162-164), `get_udp_ports_ip` (:218-243), and the binary angle table
  `get_anglehv_table` (:100-124). This tool sends only `get_` names over HTTP. The driver itself
  talks to this port, so HTTP is not counted as a control session.
- **Text commands, TCP 8002** (SDK src/utils/net_manager.h:55, `kDefaultLidarPort`): one
  connection per command; the command and a newline are sent, the reply ends with an empty line
  (SDK src/utils/net_manager.cpp:695-786, `send_command_with_fd_v_`; :832-866 opens and closes a
  connection for each command). This is the control session: every command that uses it needs
  `--driver-stopped`, and the tool never has two open at once (`sessions` counts them).
  Read: `get_i_config time` (SDK src/sdk_common/lidar_communication.cpp:68-86, the reply is
  `[section]` and `key = value` lines), `get_status` (:18-34 and :437-450; `time_config=` is
  enum InnoTimeSyncConfig, SDK src/sdk_common/inno_lidar_packet.h:88-95), `get_network`.
  Written: `set_i_config time <key> <value>` (:88-99), `set_network`, `reboot 1` (:101-104).
  One file is read and written on the same port, with another framing: PCS_ENV (set-dest, below).

What each command does:

- **probe**: HTTP only: serial number, model letter, firmware, and the MAC address from
  `GET /get-lidar-info` on the REST port 8088 where the sensor has one (a Robin E1X does; None
  elsewhere). The model stays the letter (`l` is a Robin-ELITE / Robin E1X, `w` a Robin-W): the
  fleet's PTP rules and the angle table go by it.
- **get-net**: `get_network`, `get_i_config time`, `get_status` on TCP 8002 and `get_udp_ports_ip`
  over HTTP.
- **set-net**: `set_network`. **It is known only from the vendor's closed tool**, the binary SDK
  apps/tools/lidar_util/innovusion_lidar_util (sha256 8a3e489b...c1ff3d, not stripped): its help
  text `set_network <ip> <netmask> [gateway]`, its command table (`set_network`, `get_network`),
  and the disassembly of `handle_set_network(CommandData const&, int, char const**)` at 0xc3a0.
  That routine checks the addresses (first number not 0 or 255, the address not the network's
  first or last, a netmask of leading ones and not zero, a gateway inside the network and not the
  address itself), sends `set_network` followed by twelve numbers (address, netmask, gateway, a
  missing gateway as 0 0 0 0; format string at 0x1f4f8), and, only when the reply contains
  `Invalid command`, sends `set_network <ip> <netmask> <gateway or 0>` (format at 0x1fded). This
  tool does the same two forms in the same order. Tried by hand on a Robin-W and a Falcon K (2 Dec
  2026): the twelve-number form is taken, the reply is `Set network:  IP=.. netmask=.. gateway=..`
  and `Please power cycle the LIDAR to make changes effective.`, `get_network` answers
  `IP=.. netmask=.. gateway=..` with the new values at once, and the address is taken at `reboot 1`
  (49-77 s). Other firmwares may differ, so the tool still reads `get_network` leniently (labelled
  addresses, or two or three addresses in the order of `set_network`), refuses to write when it
  cannot understand the reply and the address is not to change, and after a write watches both
  addresses: the new values at the new address are `set`; the new values stored while the sensor
  still answers at the old address are followed by `reboot 1` (unless `--no-reboot`: then
  `unverified`, `reboot: needed`); the old values still reported are `failed`.
- **set-dest**: the sensor keeps its destination in its internal file PCS_ENV, one `KEY=value` a line:
  `UDP_IP` (an address; `eth0` is broadcast; commented out, the sensor sends to nobody until a driver
  asks) and `UDP_PORT_DATA`, `UDP_PORT_MESSAGE`, `UDP_PORT_STATUS`; read at power-on (Seyond, Robin W1G
  user manual V2.2, page 13, and Falcon Prime user manual V1.0.2, page 39). The driver's own request
  (`set_udp_ports_ip=<port>,<port>,<port>`, SDK src/sdk_client/lidar_client_communication.cpp:287-292)
  carries no address, and on a real Robin E1X it answered 200 and changed nothing (9 Dec 2026); the
  maker's tool changed PCS_ENV and a restart applied it. This tool does what that tool and SDK
  apps/tools/check_net/check_net.sh:551-700 do, on TCP 8002:
  `download_internal_file PCS_ENV`, answered by a 4-byte big-endian length, the file, and its MD5 as 32
  hex digits and a NUL (SDK src/utils/net_manager.cpp:463-534, src/utils/md5.h:41); and
  `upload_internal_file PCS_ENV` followed by the same three, answered by the length (:536-680). Both were
  also seen on the wire from the maker's binary, against a fake.
  The file is read and kept; the address and the three ports are changed (all three to --data-port, as
  the driver's request has them: the driver opens each port the sensor names, SDK
  src/sdk_client/stage_client_read.cpp:859-896, and two sensors of one unit must not share one; so
  setting an earlier address and data port again does not bring back message and status ports that
  were other than the data port), every other byte stays; it is sent, read back, and only when it is exactly
  what was sent comes `reboot 1`. `set` means: the sensor restarted (its `up_time` began again), says the
  new destination in `get_udp_ports_ip`, and still has the file. When it comes back and says something
  else, the file it had is put back and it is restarted again (`failed`). When it does not come back in
  time: `unverified`. The lines it had are in the answer, `before.dest.file.lines`. `unchanged` needs both
  the file and what the sensor says now to have the address and data port asked for (other message and
  status ports alone are left, with a warning); when only the file has them, it is only restarted.
  A sensor that does not know the command: `unsupported`, nothing written. --verify-timeout is one
  limit for all of it (180 s unless given; under 80 s nothing is written: a restart takes 49-77 s). **This command has not been run
  against a real sensor**; the steps were done by hand with the maker's tool on a Robin E1X.
- **set-ptp**: the two `[time]` keys the fleet's PTP service sets (Metrolla-Inc/
  core_system_containers at 9067b4a, fs/usr/sbin/run_ptp4l.sh:190-255): `ptp_automotive 0`
  (1 is gPTP, 802.1AS: the sensor then sends no PTP to a 1588 end-to-end grandmaster) and
  `time_stamping` by the model letter of `get_model`: `h` 1, `w` and `l` 0 (:207); an unknown
  letter leaves it alone. Both are read back with `get_i_config time`. Not possible, and said:
  **L2 and peer-to-peer PTP** (the whole step is `unsupported`, nothing sent: the sensor's 1588
  client is UDP/IPv4, end-to-end, domain 0, run_ptp4l.sh:13 and :161); a **domain** other than 0;
  a **timescale** other than the one the model computes with (`w`, `l`: TAI, `h`: UTC,
  run_ptp4l.sh:171-173 and :180-183; it is the grandmaster's, no sensor setting). On a sensor whose
  `[time]` has the source keys (below), set-ptp also makes PTP the clock source.
- **set-time** (a Seyond command, not in interface version 1; proposed for version 2): the clock
  source, by the `[time]` keys `ptp_en`, `ntp_en`, `gps_pps_en` (one of them 1; all 0 is the host
  source) and, for NTP, `ntp_server`. **Found on real sensors, not in any vendor source** (Robin-W
  rwg-release-2835 and Falcon K falconk2c-215, tested 2 Dec 2026): `set_i_config
  time <key> <value>` answers `done.`; a text value must be in double quotes (`ntp_server
  "172.168.1.100"`; unquoted, the sensor answers `Invalid command parameters.` and keeps the old
  value); a change is taken at once and kept across a restart; NTP locks within 15 s
  (`get_time_sync_type` 11). The source is read from those keys: `get_status` `time_config=` follows
  them on the Falcon K but stays 0 on a Robin-W with NTP, and `get_time_sync_type` (HTTP, enum
  InnoTimeSyncType, inno_lidar_packet.h:97-114) is a state that lingers until a restart, so both
  are reported (`time_source`, `sync`) and neither is used to decide. Setting the keys turns the
  others off first, then sets the server, then turns the source on. No domain or timescale key
  exists.

- **get-hv-table** (a Seyond command, not in interface version 1): one HTTP GET of
  `/command/?get_anglehv_table` (what a live driver asks for once, before it converts compact sphere
  data: SDK src/sdk_client/lidar_client.cpp:310-329). The reply is one InnoDataPacket of an angle
  table type; it is checked as the driver image's RECORDING_METADATA check does (`check_hv_table`,
  the same function as docker/seyond_env.py's) and written to `--out` atomically, mode 0644. A
  recording of compact data (every Robin-W) replays only with this file of the sensor that made it.
  HTTP only: it needs no `--driver-stopped`. Tried on a Robin-W (rwg-release-2835) by hand on 2 Dec
  2026: 50,512 bytes, type 100, a valid checksum.

**The host source loses the time at every restart**: the sensor's clock starts again from its own
idea of the date (seen: 2021) and its clouds are stamped in seconds since the boot, near 1970, until
something sets the clock. A Seyond with no PTP grandmaster should run NTP from the unit. The tool
says so in `warnings` whenever the source is, or is to be, the host.

**Never fetch the sensor's web pages to read it**: on TCP 80 and 8088 some plain GETs act
(`:8088/reboot?safe_code=1`, `/cgi-bin/factory_reset.cgi`, `network_reset.cgi`, `safemode_boot.cgi`,
`normal_boot.cgi`, `create_backup.cgi`). This tool uses only TCP 8002 and TCP 8010.

The rules of the interface, each with a test in tests/unit/test_sensor_tool.py: reading (`Reader`)
is separate from writing (`Writer`), and the reader refuses any text that is not one of its three
read commands, and any file but PCS_ENV; every write needs `--driver-stopped`; a set command reads first, changes only what
differs, reads back, and is idempotent; never two control connections at once; what cannot be set
is said (`unsupported`).
"""

from __future__ import annotations

import argparse
import hashlib
import http.client
import ipaddress
import json
import os
import re
import socket
import struct
import sys
import time

VENDOR = "seyond"

# ---- the interface: this part is the same text in every driver repository's sensor-tool ----------

INTERFACE = 1
COMMANDS = ("probe", "get-net", "set-net", "set-dest", "set-ptp")
STEP = {"set-net": "net", "set-dest": "dest", "set-ptp": "ptp"}
EXIT = {"reported": 0, "set": 0, "unchanged": 0, "changes": 2, "refused": 1, "failed": 1, "no-answer": 1, "unsupported": 3, "unverified": 5}
PAUSE = 1.0  # seconds between two reads while a change is awaited; tests shorten it


class Stop(Exception):
    """The run ends with this outcome and message."""

    def __init__(self, outcome: str, message: str) -> None:
        super().__init__(message)
        self.outcome, self.message = outcome, message


class NoAnswer(Exception):
    """Nothing answered, or what answered is not this vendor's sensor."""


class Sessions:
    """Counts the connections of a run. A second control connection while one is open is a fault
    of this program, and is refused here before it is opened."""

    def __init__(self, control: tuple, others: tuple = ()) -> None:
        self.control, self.open_now, self.max_concurrent = control, 0, 0
        self.counts = {kind: 0 for kind in (*control, *others)}

    def opening(self, kind: str) -> None:
        if kind in self.control:
            if self.open_now:
                raise RuntimeError(f"a second control connection ({kind}) while one is open")
            self.open_now += 1
            self.max_concurrent = max(self.max_concurrent, self.open_now)
        self.counts[kind] += 1

    def not_opened(self, kind: str) -> None:
        """The connection just announced was never made."""
        self.counts[kind] -= 1
        self.closed(kind)

    def closed(self, kind: str) -> None:
        if kind in self.control:
            self.open_now -= 1

    def report(self) -> dict:
        return {**self.counts, "max_concurrent": self.max_concurrent}


class _Parser(argparse.ArgumentParser):
    def error(self, message: str) -> None:  # argparse would print usage and exit 2
        raise Stop("refused", f"usage: {message}")


def ipv4(text: str) -> str:
    try:
        return str(ipaddress.IPv4Address(text))
    except ValueError:
        raise argparse.ArgumentTypeError(f"{text!r} is not an IPv4 address") from None


def netmask(text: str) -> str:
    text = ipv4(text)
    bits = int(ipaddress.IPv4Address(text))
    if bits == 0 or (~bits & 0xFFFFFFFF) & ((~bits & 0xFFFFFFFF) + 1):
        raise argparse.ArgumentTypeError(f"{text} is not a netmask")
    return text


def number(low: int, high: int):
    def parse(text: str) -> int:
        if not text.isascii() or not text.isdigit() or not low <= int(text) <= high:
            raise argparse.ArgumentTypeError(f"{text!r} is not a number from {low} to {high}")
        return int(text)
    return parse


def seconds(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = -1.0
    if not 0 <= value <= 3600:
        raise argparse.ArgumentTypeError(f"{text!r} is not a number of seconds from 0 to 3600")
    return value


def parse_arguments(argv: list, extra=None) -> argparse.Namespace:
    """The arguments of interface version 1. `extra(parser, command)` adds a vendor's own options."""
    parser = _Parser(prog="sensor-tool", add_help=False, allow_abbrev=False)
    commands = parser.add_subparsers(dest="command", parser_class=_Parser, required=True)
    for name in COMMANDS:
        sub = commands.add_parser(name, add_help=False, allow_abbrev=False)
        sub.add_argument("--ip", type=ipv4, required=True)
        sub.add_argument("--model", default="")
        sub.add_argument("--dev-port", type=number(1, 65535), default=None)
        sub.add_argument("--timeout", type=seconds, default=5.0)
        sub.add_argument("--driver-stopped", action="store_true")
        if name == "set-net":
            sub.add_argument("--new-ip", type=ipv4, required=True)
            sub.add_argument("--netmask", type=netmask, required=True)
            sub.add_argument("--gateway", type=ipv4, required=True)
            sub.add_argument("--no-reboot", action="store_true")
        elif name == "set-dest":
            sub.add_argument("--dest-ip", type=ipv4, required=True)
            sub.add_argument("--data-port", type=number(1, 65535), required=True)
        elif name == "set-ptp":
            sub.add_argument("--transport", choices=("L2", "UDPv4"), required=True)
            sub.add_argument("--domain", type=number(0, 127), required=True)
            sub.add_argument("--delay-mechanism", choices=("E2E", "P2P"), required=True)
            sub.add_argument("--timescale", choices=("UTC", "TAI"), required=True)
            sub.add_argument("--profile", choices=("1588v2",), default="1588v2")
            sub.add_argument("--clock-source", choices=("ptp",), default="ptp")
        if name in STEP:
            sub.add_argument("--dry-run", action="store_true")
            sub.add_argument("--verify-timeout", type=seconds, default=60.0)
        if extra is not None:
            extra(sub, name)
    args = parser.parse_args(argv)
    args.dry_run = bool(getattr(args, "dry_run", False))
    args.writes = args.command in STEP and not args.dry_run
    return args


def blank(vendor: str) -> dict:
    return {"sensor_tool": INTERFACE, "vendor": vendor, "command": None, "ip": None, "outcome": None, "exit_code": None,
            "message": "", "identity": None, "before": None, "wanted": None, "after": None, "changed": [], "unsupported": [],
            "reboot": "none", "verified": None, "answers_at": None, "sessions": None, "warnings": []}


def blank_state() -> dict:
    return {"net": {"ip": None, "netmask": None, "gateway": None}, "dest": {"ip": None, "data_port": None},
            "ptp": {"clock_source": None, "profile": None, "transport": None, "domain": None, "status": None}, "channel": None}


def blank_identity(vendor: str) -> dict:
    return {"vendor": vendor, "model": None, "serial": None, "mac": None, "firmware": None}


def source_address(ip: str):
    """The address of this host that a packet to `ip` would leave from, or None. Sends nothing."""
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        probe.connect((ip, 9))
        return probe.getsockname()[0]
    except OSError:
        return None
    finally:
        probe.close()


def check_new_address(new_ip: str, mask: str, gateway: str) -> None:
    """Refuse an address that is no host address of its network, a gateway outside it, and an address
    this host could not reach afterwards: it has no address of its own in that network."""
    network = ipaddress.IPv4Network(f"{new_ip}/{mask}", strict=False)
    address = ipaddress.IPv4Address(new_ip)
    if address.is_multicast or address.is_unspecified or address.is_loopback and not ALLOW_LOOPBACK:
        raise Stop("refused", f"{new_ip} is not an address a sensor can have")
    if network.prefixlen < 31 and address in (network.network_address, network.broadcast_address):
        raise Stop("refused", f"{new_ip} is the network or broadcast address of {network}")
    if gateway != "0.0.0.0" and (ipaddress.IPv4Address(gateway) not in network or gateway == new_ip):
        raise Stop("refused", f"the gateway {gateway} is not another address of {network}")
    source = source_address(new_ip)
    if source is None or ipaddress.IPv4Address(source) not in network:
        raise Stop("refused", f"this host has no address in {network}, so the sensor could not be reached at {new_ip} afterwards; nothing was sent")
    if source == new_ip and not ALLOW_LOOPBACK:
        raise Stop("refused", f"{new_ip} is this host's own address")


ALLOW_LOOPBACK = False  # tests set it: their fake sensors are on loopback addresses


def differing(step: str, wanted: dict, have: dict) -> list:
    """The settings of `wanted` that `have` does not already have, as "step.key"."""
    return [f"{step}.{key}" for key, value in wanted.items() if (have or {}).get(key) != value]


def await_state(deadline: float, read, good):
    """Read until `good(state)` or the deadline: (the last state read or None, whether it was good).
    `read` returns None when nothing answered."""
    last = None
    while True:
        state = read()
        if state is not None:
            last = state
            if good(state):
                return state, True
        if time.monotonic() + PAUSE > deadline:
            return last, False
        time.sleep(PAUSE)


class Run:
    """One run of the tool: its arguments, its answer and its connections."""

    def __init__(self, args: argparse.Namespace, out: dict, sessions: Sessions) -> None:
        self.args, self.out, self.sessions = args, out, sessions

    def warn(self, text: str) -> None:
        if text not in self.out["warnings"]:
            self.out["warnings"].append(text)

    def cannot(self, setting: str, reason: str) -> None:
        self.out["unsupported"].append({"setting": setting, "reason": reason})

    def need_stopped(self, what: str) -> None:
        if not self.args.driver_stopped:
            raise Stop("refused", f"{what} needs --driver-stopped: the driver's own connection to the sensor must be closed first; nothing was sent")


def public(state):
    """`state` without the tool's own notes (keys that start with '_')."""
    if state is None:
        return None
    return {key: ({k: v for k, v in value.items() if not k.startswith("_")} if isinstance(value, dict) else value)
            for key, value in state.items()}


def settle(run: Run, step: str, wanted: dict, state: dict) -> list:
    """Note what is wanted and what differs. Ends the run when nothing differs, or on a dry run."""
    out = run.out
    out["before"], out["wanted"] = public(state), {step: wanted}
    out["changed"] = differing(step, wanted, state[step])
    if not out["changed"]:
        out["after"], out["verified"], out["answers_at"] = public(state), True, run.args.ip
        raise Stop("unchanged", f"{step} is already as asked; nothing was sent")
    if run.args.dry_run:
        raise Stop("changes", f"would change {', '.join(out['changed'])}")
    return out["changed"]


def finish(run: Run, step: str, wanted: dict, state, good: bool, at) -> None:
    out = run.out
    out["after"], out["verified"], out["answers_at"] = public(state), good, at
    if good:
        raise Stop("set", f"{', '.join(out['changed'])} set and read back")
    still = differing(step, wanted, state[step]) if state else out["changed"]
    raise Stop("unverified", f"the change was sent, and the sensor did not answer with the new values within "
               f"{run.args.verify_timeout:g} s (still different: {', '.join(still)})")


def run_tool(argv, vendor: str, sessions: Sessions, handlers: dict, extra=None, stdout=None) -> int:
    """Parse, run one command, print the one JSON object, return the exit status."""
    out = blank(vendor)
    words = list(sys.argv[1:] if argv is None else argv)
    if words and words[0] in COMMANDS:
        out["command"] = words[0]
    try:
        args = parse_arguments(words, extra)
        out["ip"] = args.ip
        if args.writes and not args.driver_stopped:
            raise Stop("refused", f"{args.command} writes to the sensor and needs --driver-stopped; nothing was sent")
        handlers[args.command](Run(args, out, sessions))
        raise RuntimeError("the command ended without an outcome")
    except Stop as stop:
        out["outcome"], out["message"] = stop.outcome, stop.message
    except NoAnswer as exc:  # after a change was sent, silence is "not read back", not "nothing there"
        out["outcome"], out["message"] = "unverified" if out.get("_wrote") else "no-answer", str(exc)
    except Exception as exc:  # noqa: BLE001 - the answer is always one JSON object
        out["outcome"] = "unverified" if out.get("_wrote") else "failed"
        out["message"] = f"{type(exc).__name__}: {exc}"
    out.pop("_wrote", None)
    out["exit_code"], out["sessions"] = EXIT[out["outcome"]], sessions.report()
    print(json.dumps(out), file=stdout or sys.stdout, flush=True)
    return out["exit_code"]


# ---- Seyond: the two channels ------------------------------------------------------------------------

PORTS = {"command": 8002, "http": 8010, "rest": 8088}  # net_manager.h:55 kDefaultLidarPort; apps/example/demo.cpp:54
HTTP_READS = ("sn", "model", "fw_version", "udp_ports_ip", "time_sync_type")  # lidar_client_communication.cpp:162-172, :218-243; time_sync_type: tried on the sensors
HTTP_TABLE = "anglehv_table"  # binary, lidar_client_communication.cpp:100-124 get_anglehv_table
READ_COMMANDS = ("get_network", "get_i_config time", "get_status")
# enum InnoTimeSyncConfig (inno_lidar_packet.h:88-95), the time_config= of get_status
TIME_SOURCES = {0: "host", 1: "ptp", 2: "gps", 3: "file", 4: "ntp"}
# the [time] keys that choose the clock source, each 0 or 1; all 0 is the host (tried on the sensors)
SOURCE_KEYS = {"ptp": "ptp_en", "ntp": "ntp_en", "gps": "gps_pps_en"}
# enum InnoTimeSyncType (inno_lidar_packet.h:97-114), the answer of get_time_sync_type
SYNC_STATES = ("none", "recorded", "host", "gps-init", "gps-locked", "gps-unlocked", "ptp-init", "ptp-locked", "ptp-unlocked",
               "file-init", "ntp-init", "ntp-locked", "ntp-unlocked", "gps-lost", "ptp-lost", "ntp-lost")
HOST_CLOCK = ("the host source loses the sensor's time at every restart: its clouds are then stamped in seconds since the boot "
              "(near 1970) until something sets its clock; with no PTP grandmaster, run NTP from the unit (set-time --source ntp)")
# run_ptp4l.sh:207 WANT_BY_MODEL: the [time] time_stamping each model's PTP client needs
TIME_STAMPING = {"h": 1, "w": 0, "l": 0}
# run_ptp4l.sh:171-173, :180-183: what each model takes the time on the wire to be
TIMESCALE = {"h": "UTC", "w": "TAI", "l": "TAI"}
# The sensor's file with its stream destination, and the two commands for it (net_manager.cpp:463-680)
FILE_READ, FILE_WRITE = "download_internal_file PCS_ENV", "upload_internal_file PCS_ENV"
FILE_MAX = 65536  # bytes; the manuals' files are under 1 kB. A text reply read as a length is far above it
DEST_KEYS = {"ip": "UDP_IP", "data_port": "UDP_PORT_DATA", "message_port": "UDP_PORT_MESSAGE", "status_port": "UDP_PORT_STATUS"}
DEST_TIMEOUT = 180.0  # set-dest's own --verify-timeout: one restart (49-77 s), and one more to put the file back
RESTART = 80.0  # seconds: set-dest sends nothing with less time than one restart may take (49-77 s seen)
SETTLE = 10.0  # seconds a restarted sensor may say another destination before that is taken as its answer
INVALID = "Invalid command"  # the reply handle_set_network looks for (innovusion_lidar_util, 0x1fddd)
POLL_TIMEOUT = 2.0  # seconds one read may take while a change is awaited
_QUAD = r"(?<![\d.])(\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3})(?![\d.])"
_LABELS = (("gateway", r"gate\s*way|\bgw\b|router"), ("netmask", r"net\s*mask|subnet|\bmask\b"), ("ip", r"\bip\b|ip_?addr|address|\baddr\b"))


def _exchange(run: "Run", ip: str, text: str, wait: float) -> str:
    """One command on TCP 8002: connect, send the line, read to the empty line, close. Used only by
    Reader.command and Writer.command, which decide what `text` may be."""
    run.sessions.opening("command")
    try:
        sock = socket.create_connection((ip, PORTS["command"]), timeout=max(wait, 0.2))
    except OSError as exc:
        run.sessions.not_opened("command")
        raise NoAnswer(f"no connection to {ip}, TCP port {PORTS['command']} ({exc.strerror or exc})") from None
    data = b""
    try:
        sock.sendall(text.encode("ascii") + b"\n")
        while b"\n\n" not in data and len(data) < 65536:
            chunk = sock.recv(4096)
            if not chunk:
                break  # a reply without the empty line, ended by the sensor (net_manager.cpp:753-760)
            data += chunk
    except OSError as exc:
        if not data:
            raise NoAnswer(f"no reply from {ip}, TCP port {PORTS['command']}, to {text.split()[0]} ({exc.strerror or exc})") from None
    finally:
        sock.close()
        run.sessions.closed("command")
    if not data:
        raise NoAnswer(f"an empty reply from {ip}, TCP port {PORTS['command']}, to {text.split()[0]}")
    return data.decode("utf-8", "replace").strip()


class NoFile(Exception):
    """The sensor answered a file command with something else than the file."""


def _transfer(run: "Run", ip: str, parts: tuple, wait: float, enough) -> bytes:
    """One file command on TCP 8002: connect, send `parts` one after the other as the maker's tool
    does, read until `enough(data)` or the sensor closes, close. Used only by Reader.pcs_env and
    Writer.put_pcs_env, which decide what is sent."""
    run.sessions.opening("command")
    try:
        sock = socket.create_connection((ip, PORTS["command"]), timeout=max(wait, 0.2))
    except OSError as exc:
        run.sessions.not_opened("command")
        raise NoAnswer(f"no connection to {ip}, TCP port {PORTS['command']} ({exc.strerror or exc})") from None
    data, limit = b"", time.monotonic() + 2 * max(wait, 0.2)
    try:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            for part in parts:
                sock.sendall(part)
        except OSError:
            pass  # a sensor that refuses the command may answer and close before it has all of it: read what it said
        while not enough(data) and time.monotonic() < limit:
            chunk = sock.recv(65536)
            if not chunk:
                break
            data += chunk
    except OSError:
        pass  # what came is judged by the caller
    finally:
        sock.close()
        run.sessions.closed("command")
    return data


def _md5(data: bytes) -> bytes:
    """The checksum the protocol has: 32 hex digits and a NUL (md5.h:41)."""
    return hashlib.md5(data, usedforsecurity=False).hexdigest().encode() + b"\0"


class Reader:
    """Everything that reads a sensor. It can send three commands on TCP 8002, all reads, ask there for
    the one file PCS_ENV, and send HTTP GETs of five text `get_` names and the angle table; anything
    else is refused here, before a connection is opened."""

    def __init__(self, run: "Run") -> None:
        self.run = run

    def _get(self, ip: str, name: str, wait: float, limit: int):
        if name not in HTTP_READS and name != HTTP_TABLE:
            raise RuntimeError(f"the reader does not ask for get_{name}")
        self.run.sessions.opening("http")
        connection = http.client.HTTPConnection(ip, PORTS["http"], timeout=max(wait or self.run.args.timeout, 0.2))
        try:
            connection.request("GET", f"/command/?get_{name}", headers={"Connection": "close"})
            answer = connection.getresponse()
            body = answer.read(limit)
            return body if answer.status == 200 else None
        except (OSError, http.client.HTTPException):
            return None
        finally:
            connection.close()
            self.run.sessions.closed("http")

    def lidar_info(self, ip: str, wait: float = 0.0):
        """The JSON of `GET /get-lidar-info` on the sensor's REST port (8088), or None. A real Robin E1X
        (firmware robine-lite-release-1027, 9 Dec 2026) answers it with its MAC address in
        mfginfo.MAC; its link page on that port names it a read (tests/fixtures/sensor_tool/). Only
        this one path is ever asked on that port: other paths there change the sensor."""
        self.run.sessions.opening("http")
        connection = http.client.HTTPConnection(ip, PORTS["rest"], timeout=max(min(wait or self.run.args.timeout, 2.0), 0.2))
        try:
            connection.request("GET", "/get-lidar-info", headers={"Connection": "close"})
            answer = connection.getresponse()
            body = answer.read(65536)
            return json.loads(body.decode("utf-8", "replace")) if answer.status == 200 else None
        except (OSError, http.client.HTTPException, ValueError):
            return None
        finally:
            connection.close()
            self.run.sessions.closed("http")

    def http(self, ip: str, name: str, wait: float = 0.0):
        """The body of `GET /command/?get_<name>`, or None when nothing answers or the sensor says no."""
        if name not in HTTP_READS:
            raise RuntimeError(f"the reader does not ask for get_{name}")
        body = self._get(ip, name, wait, 65536)
        return None if body is None else body.decode("utf-8", "replace").strip()

    def table(self, ip: str, wait: float = 0.0):
        """The bytes of `GET /command/?get_anglehv_table` (at most one byte more than a table may
        be), or None when nothing answers or the sensor says no."""
        return self._get(ip, HTTP_TABLE, wait, HV_TABLE_MAX + 1)

    def command(self, ip: str, text: str, wait: float = 0.0) -> str:
        if text not in READ_COMMANDS:
            raise RuntimeError(f"the reader does not send {text.split()[0] if text.split() else 'an empty command'!r}")
        self.run.need_stopped(f"{text.split()[0]} uses the sensor's command port (TCP {PORTS['command']}), a control session, which")
        return _exchange(self.run, ip, text, wait or self.run.args.timeout)

    def pcs_env(self, ip: str, wait: float = 0.0) -> bytes:
        """The bytes of the sensor's file PCS_ENV, with its checksum checked. NoAnswer when nothing or
        only a part came, NoFile when the sensor answered with something else."""
        self.run.need_stopped(f"{FILE_READ.split()[0]} uses the sensor's command port (TCP {PORTS['command']}), a control session, which")

        def size(data: bytes) -> int:
            return struct.unpack(">I", data[:4])[0]

        def enough(data: bytes) -> bool:  # an oversized "length" is text: read on to its empty line
            if len(data) < 4:
                return False
            return len(data) >= 4 + size(data) + 33 if size(data) <= FILE_MAX else b"\n\n" in data or len(data) >= 4096
        data = _transfer(self.run, ip, (FILE_READ.encode() + b"\n",), wait or self.run.args.timeout, enough)
        if len(data) >= 4 and size(data) > FILE_MAX:
            raise NoFile(f"it answers {data[:60].decode('utf-8', 'replace').strip()!r} to {FILE_READ}")
        if len(data) < 4 or len(data) < 4 + size(data) + 33:
            raise NoAnswer(f"no whole answer from {ip}, TCP port {PORTS['command']}, to {FILE_READ} ({len(data)} bytes came)")
        content, checksum = data[4:4 + size(data)], data[4 + size(data):4 + size(data) + 33]
        if checksum != _md5(content):
            raise NoAnswer(f"the file PCS_ENV came from {ip} with a wrong checksum")
        return content


class Writer:
    """Everything that changes a sensor. Made only in a run that writes with the driver stopped."""

    def __init__(self, run: "Run") -> None:
        if not run.args.writes or not run.args.driver_stopped:
            raise Stop("refused", "a write needs --driver-stopped and no --dry-run; nothing was sent")
        self.run, self.reply = run, ""

    def command(self, ip: str, text: str) -> str:
        self.run.out["_wrote"] = True
        return _exchange(self.run, ip, text, max(self.run.args.timeout, 2.0))  # the SDK gives a set 2 s (lidar_communication.cpp:89)

    def set_time(self, ip: str, key: str, value) -> None:
        """`set_i_config time <key> <value>` (lidar_communication.cpp:88-99; run_ptp4l.sh:235, :250). A text
        value goes in double quotes: unquoted, the sensor answers `Invalid command parameters.` and keeps
        the old value (tried on the sensors)."""
        if key in ("ptp_automotive", "time_stamping", *SOURCE_KEYS.values()) and value in (0, 1):
            text = str(value)
        elif key == "ntp_server" and isinstance(value, str) and _address(value) == value:
            text = f'"{value}"'
        else:
            raise RuntimeError(f"[time] {key} {value} is not a setting this tool writes")
        reply = self.command(ip, f"set_i_config time {key} {text}")
        if "invalid" in reply.lower():
            raise Stop("failed", f"the sensor refused set_i_config time {key} {text}: {reply[:80]!r}")

    def set_network(self, ip: str, new_ip: str, mask: str, gateway: str) -> bool:
        """What handle_set_network of the vendor's tool sends: twelve numbers first, and the three
        addresses only when the sensor answers `Invalid command`. False: it knows neither form."""
        numbers = " ".join(part for address in (new_ip, mask, gateway) for part in address.split("."))
        reply = self.command(ip, f"set_network {numbers}")
        if INVALID in reply:
            reply = self.command(ip, f"set_network {new_ip} {mask} {'0' if gateway == '0.0.0.0' else gateway}")
        self.reply = reply
        return INVALID not in reply

    def put_pcs_env(self, ip: str, content: bytes) -> bytes:
        """Send the file PCS_ENV as the maker's tool does (net_manager.cpp:536-680). Returns the reply, which
        is the length sent when the sensor took it. The file is read back by the caller either way."""
        if not 0 < len(content) <= FILE_MAX:
            raise RuntimeError(f"a PCS_ENV of {len(content)} bytes is not one this tool writes")
        self.run.out["_wrote"] = True
        parts = (FILE_WRITE.encode() + b"\n", struct.pack(">I", len(content)), content, _md5(content))
        return _transfer(self.run, ip, parts, max(self.run.args.timeout, 2.0), lambda data: len(data) >= 4)

    def reboot(self, ip: str) -> None:
        """`reboot 1` (lidar_communication.cpp:101-104, set_reboot)."""
        try:
            self.command(ip, "reboot 1")
        except NoAnswer:
            pass  # a sensor that restarts may not answer


# ---- Seyond: reading ------------------------------------------------------------------------------------


def _address(text: str):
    try:
        return str(ipaddress.IPv4Address(text))
    except ValueError:
        return None


def _is_netmask(text: str) -> bool:
    bits = int(ipaddress.IPv4Address(text))
    return bits != 0 and not (~bits & 0xFFFFFFFF) & ((~bits & 0xFFFFFFFF) + 1)


def parse_network(reply: str):
    """{"ip", "netmask", "gateway"} from a `get_network` reply, or None when it is not understood.
    The form of the reply is in no source: labelled addresses are taken by their labels, and
    otherwise two or three addresses are taken in the order `set_network` has them, when the second
    is a netmask. A gateway of 0.0.0.0, or none, is no gateway."""
    found = {}
    for line in re.split(r"[\n;,]", reply):
        quads = [_address(q) for q in re.findall(_QUAD, line)]
        if len(quads) != 1 or quads[0] is None:
            continue
        label = line[:line.index(re.search(_QUAD, line).group(1))].lower()
        for key, pattern in _LABELS:
            if re.search(pattern, label):
                found.setdefault(key, quads[0])
                break
    if "ip" not in found or "netmask" not in found:
        quads = [_address(q) for q in re.findall(_QUAD, reply)]
        if None in quads or len(quads) not in (2, 3):
            return None
        found = dict(zip(("ip", "netmask", "gateway"), quads))
    if not _is_netmask(found["netmask"]) or found["ip"] == "0.0.0.0":
        return None
    gateway = found.get("gateway")
    return {"ip": found["ip"], "netmask": found["netmask"], "gateway": None if gateway in (None, "0.0.0.0") else gateway}


def parse_config(reply: str) -> dict:
    """The `key = value` lines of a get_i_config reply (lidar_communication.cpp:74; run_ptp4l.sh:221-225)."""
    found = {}
    for line in reply.splitlines():
        key, sign, value = line.partition("=")
        if sign and key.strip():
            value = value.strip()
            found[key.strip()] = int(value) if re.fullmatch(r"-?\d+", value) else value
    return found


def identify(reader: Reader, ip: str, wait: float = 0.0) -> dict:
    """Who answers at `ip`, over HTTP alone: NoAnswer unless it answers get_sn as a Seyond does."""
    serial = reader.http(ip, "sn", wait)
    if not serial or len(serial) > 64 or not serial.isprintable():
        raise NoAnswer(f"no Seyond answers at {ip}: no serial number from http://{ip}:{PORTS['http']}/command/?get_sn")
    identity = blank_identity(VENDOR)
    model = reader.http(ip, "model", wait) or ""
    model = model.split(":", 1)[1].strip() if model.lower().startswith("model:") else model  # "model: w" on TCP 8002 (lidar_communication.cpp:335)
    firmware = (reader.http(ip, "fw_version", wait) or "").splitlines()
    identity.update(serial=serial, model=model[:32] or None, firmware=firmware[0].strip()[:120] if firmware and firmware[0].strip() else None)
    identity["mac"] = mac_of(reader.lidar_info(ip, wait), serial)
    return identity


def mac_of(info, serial: str):
    """The MAC address in a get-lidar-info answer (mfginfo.MAC, written with '-'), lowercase with ':';
    None when there is none, it is not a MAC address, or the answer is another sensor's (serial)."""
    if not isinstance(info, dict) or not isinstance(info.get("mfginfo"), dict):
        return None
    if str(info.get("sn") or info["mfginfo"].get("SN") or serial) != serial:
        return None
    mac = str(info["mfginfo"].get("MAC", "")).strip().lower().replace("-", ":")
    return mac if re.fullmatch(r"[0-9a-f]{2}(:[0-9a-f]{2}){5}", mac) else None


def letter(identity: dict):
    """The model letter the fleet's script goes by: the first character of get_model (run_ptp4l.sh:217-220)."""
    return (identity.get("model") or "")[:1].lower() or None


def read_net(run: Run, reader: Reader, ip: str, state: dict, wait: float = 0.0) -> None:
    reply = reader.command(ip, "get_network", wait)
    found = None if INVALID in reply else parse_network(reply)
    if found is None:
        state["net"].update(ip=ip, _read=False)  # it answers there; what it has stored is not known
        run.warn("the sensor's reply to get_network was not understood" + (" (it does not know the command)" if INVALID in reply else "")
                 + f": its netmask and gateway are not known, and its address is given as where it answers ({reply[:80]!r})")
        return
    state["net"].update(found, _read=True)
    if found["ip"] != ip:
        run.warn(f"the sensor answers at {ip} and says its address is {found['ip']}: an address it takes at its next restart")


def read_ptp(run: Run, reader: Reader, ip: str, state: dict, wait: float = 0.0) -> None:
    config = parse_config(reader.command(ip, "get_i_config time", wait))
    ptp = state["ptp"]
    for key in ("ptp_automotive", "time_stamping", *SOURCE_KEYS.values()):
        ptp[key] = config.get(key)
    if config.get("ptp_automotive") == 0:  # the 1588 client: UDP/IPv4, end-to-end (run_ptp4l.sh:13, :161)
        ptp.update(profile="1588v2", transport="UDPv4", delay_mechanism="E2E")
    elif config.get("ptp_automotive") == 1:  # gPTP, 802.1AS (run_ptp4l.sh:192-193)
        ptp.update(profile="gPTP", transport="L2", delay_mechanism="P2P")
    found = re.search(r"time_config=(-?\d+)", reader.command(ip, "get_status", wait))  # lidar_communication.cpp:21
    ptp["time_source"] = TIME_SOURCES.get(int(found.group(1)), f"unknown({found.group(1)})") if found else None
    time_state = state["time"]
    time_state.update({key: config.get(key) for key in (*SOURCE_KEYS.values(), "ntp_server")})
    if isinstance(time_state["ntp_server"], str):
        time_state["ntp_server"] = time_state["ntp_server"].strip('"') or None
    time_state["source"] = source_of(config)
    sync = reader.http(ip, "time_sync_type", wait)
    time_state["sync"] = SYNC_STATES[int(sync)] if sync and sync.isdigit() and int(sync) < len(SYNC_STATES) else None
    if time_state["source"] is not None:
        ptp["clock_source"] = time_state["source"]  # the [time] keys say it
    else:
        # A sensor without the source keys: given only when the sensor says PTP: the host compares
        # this key with "ptp". What the sensor says is always in time_source.
        ptp["clock_source"] = "ptp" if ptp["time_source"] == "ptp" else None


def source_of(config: dict):
    """The clock source the [time] keys choose: ptp, ntp, gps, host (all 0), or None when the
    sensor has none of the keys, or more than one is on."""
    present = {source: config[key] for source, key in SOURCE_KEYS.items() if key in config}
    if not present:
        return None
    on = [source for source, value in present.items() if value == 1]
    return on[0] if len(on) == 1 else "host" if not on else None


def read_dest(reader: Reader, ip: str, state: dict, wait: float = 0.0) -> None:
    """Where the sensor sends now, as `get_udp_ports_ip` says: data, message and status port, then
    the address (lidar_client_communication.cpp:235-237).

    `persistent`: True for a multicast address. The driver's own request carries ports and no address
    and makes the sensor send to the host that asked (unicast), so a multicast destination is one the
    sensor keeps: on a real Robin E1X (9 Dec 2026) it is the UDP_IP and UDP_PORT_* lines of its
    internal file PCS_ENV, which set-dest changes and the driver's request does not. False otherwise:
    what a unicast destination came from is not known here (get-net does not read the file)."""
    parts = [part.strip() for part in (reader.http(ip, "udp_ports_ip", wait) or "").split(",")]
    dest = state["dest"]
    dest["persistent"] = False
    if len(parts) >= 4 and all(part.isdigit() for part in parts[:3]):
        address = _address(parts[3])
        dest.update(ip=None if address in (None, "0.0.0.0") else address, data_port=int(parts[0]) or None,
                    message_port=int(parts[1]) or None, status_port=int(parts[2]) or None)
        dest["persistent"] = bool(dest["ip"]) and ipaddress.IPv4Address(dest["ip"]).is_multicast


def state_of(run: Run, reader: Reader, ip: str, parts: tuple, wait: float = 0.0) -> dict:
    state = blank_state()
    state["channel"] = "tcp8002+http"
    # A Seyond's own part of the state (hostd ignores keys it does not know): the clock source.
    state["time"] = {"source": None, "ntp_server": None, **{key: None for key in SOURCE_KEYS.values()}, "sync": None}
    if "net" in parts:
        read_net(run, reader, ip, state, wait)
    if "ptp" in parts:
        read_ptp(run, reader, ip, state, wait)
    if "dest" in parts:
        read_dest(reader, ip, state, wait)
    return state


# ---- Seyond: the commands ----------------------------------------------------------------------------


def whole(run: Run, step: str, cannot: list) -> None:
    """The whole step cannot be done on this sensor: exit 3, nothing sent."""
    run.out["unsupported"] = [{"setting": setting, "reason": reason} for setting, reason in cannot]
    raise Stop("unsupported", f"{step} cannot be set on this sensor: {'; '.join(reason for _, reason in cannot)}; nothing was sent")


def probe(run: Run) -> None:
    run.out["identity"] = identity = identify(Reader(run), run.args.ip)
    raise Stop("reported", f"a Seyond answers at {run.args.ip} (serial number {identity['serial']}, model {identity['model'] or 'not said'})")


def get_net(run: Run) -> None:
    run.need_stopped(f"reading a Seyond's settings uses its command port (TCP {PORTS['command']}), a control session, which")
    reader, ip = Reader(run), run.args.ip
    run.out["identity"] = identify(reader, ip)
    run.out["after"] = after = public(state_of(run, reader, ip, ("net", "ptp", "dest")))
    if after["time"]["source"] == "host":
        run.warn(HOST_CLOCK)
    raise Stop("reported", f"the settings of the Seyond at {ip}")


def _dest_line(key: str) -> "re.Pattern":
    """One line of PCS_ENV that sets `key`: indent, KEY=, the value, and nothing else but a comment."""
    return re.compile(rb"([ \t]*" + key.encode() + rb"=)([^\s#]*)([ \t]*(?:[ \t]#[^\r\n]*)?\r?\n?)")


def parse_pcs_env(content: bytes) -> dict:
    """What PCS_ENV says of the destination: the text of each value (None: no such line, or only a
    commented one), and the lines themselves. Refused when it is not understood: no destination
    line at all, a key set twice, or a value that is not one word."""
    lines = content.splitlines(keepends=True) if b"\0" not in content else []
    found = {name: None for name in DEST_KEYS}
    said = []
    for line in lines:
        for name, key in DEST_KEYS.items():
            if re.match(rb"[ \t]*(#[# \t]*)?" + key.encode() + rb"[ \t]*=", line):
                said.append(line.strip().decode("utf-8", "replace")[:120])
                if line.lstrip().startswith(b"#"):
                    continue
                match = _dest_line(key).fullmatch(line)
                if match is None or not match.group(2) or found[name] is not None:
                    raise Stop("refused", f"the sensor's file PCS_ENV is not understood at {said[-1]!r}; nothing was written")
                found[name] = match.group(2).decode("utf-8", "replace")[:120]
    if not said:
        raise Stop("refused", f"the sensor's file PCS_ENV ({len(content)} bytes) has no line for its destination (UDP_IP, "
                   "UDP_PORT_DATA); nothing was written")
    return {**found, "lines": said[:12], "bytes": len(content), "sha256": hashlib.sha256(content).hexdigest()}


def edit_pcs_env(content: bytes, wanted: dict) -> bytes:
    """`content` with the values of `wanted`, every other byte as it was. A key with no line of its own
    gets one after its commented line, or after the last destination line."""
    lines = content.splitlines(keepends=True)
    for name, key in DEST_KEYS.items():
        value = str(wanted[name]).encode()
        pattern, places = _dest_line(key), []
        for index, line in enumerate(lines):
            match = pattern.fullmatch(line)
            if match is not None:
                lines[index] = match.group(1) + value + match.group(3)
                break
            if re.match(rb"[ \t]*#[# \t]*" + key.encode() + rb"[ \t]*=", line):
                places.append((1, index))
            elif re.match(rb"[ \t]*(#[# \t]*)?UDP_(IP|PORT_[A-Z_]+)[ \t]*=", line):
                places.append((0, index))
        else:
            index = max(places)[1]
            end = b"\r\n" if lines[index].endswith(b"\r\n") else b"\n"
            if not lines[index].endswith(b"\n"):
                lines[index] += end
            lines.insert(index + 1, key.encode() + b"=" + value + end)
    return b"".join(lines)


def uptime(reader: Reader, ip: str, wait: float = 0.0):
    """`up_time=` of get_status, a hexadecimal number (lidar_communication.cpp:21), or None. Only
    compared with another one: a smaller one later is a restart."""
    found = re.search(r"up_time=([0-9a-fA-F]+)", reader.command(ip, "get_status", wait))
    return int(found.group(1), 16) if found else None


def check_destination(dest_ip: str, sensor_ip: str) -> None:
    address = ipaddress.IPv4Address(dest_ip)
    if address.is_loopback and ALLOW_LOOPBACK and dest_ip != sensor_ip:
        return
    if dest_ip.startswith("0.") or address.is_loopback or address.is_reserved or dest_ip == sensor_ip:
        raise Stop("refused", f"{dest_ip} is not an address a sensor can send to; nothing was sent")


def file_now(reader: Reader, ip: str, wait: float = 0.0):
    """PCS_ENV read back after a write, three tries: its bytes, or None."""
    for left in (2, 1, 0):
        try:
            return reader.pcs_env(ip, wait)
        except (NoAnswer, NoFile):
            if left:
                time.sleep(PAUSE)
    return None


def after_restart(run: Run, reader: Reader, serial: str, up, deadline: float, good):
    """Watch a sensor that was told to restart: (the state it answers with or None, whether it
    restarted, whether `good(state)` held; None when the deadline came first). It still answers for a
    moment after `reboot 1`, with what it had: nothing is judged before the restart is seen, by an
    `up_time` smaller than `up` or, without one, by a time without an answer."""
    ip, missed, restarted, wrong_since = run.args.ip, False, False, None
    while True:
        state, fine = None, False
        try:
            who = identify(reader, ip, POLL_TIMEOUT)
            if who["serial"] != serial:
                raise Stop("failed", f"another sensor answers at {ip} (serial number {who['serial']}, not {serial}) after the restart")
            now = uptime(reader, ip, POLL_TIMEOUT)
            state = state_of(run, reader, ip, ("ptp", "dest"), POLL_TIMEOUT)
            restarted = restarted or (now < up if None not in (now, up) else missed)
            fine = good(state)
        except NoAnswer:
            state, missed, wrong_since = None, True, None
        if state is not None and restarted:
            if fine:
                return state, True, True
            wrong_since = wrong_since or time.monotonic()
            if time.monotonic() - wrong_since >= SETTLE:
                return state, True, False
        if time.monotonic() + PAUSE > deadline:
            return state, restarted, True if fine else None
        time.sleep(PAUSE)


def set_dest(run: Run) -> None:
    """The destination in the sensor's file PCS_ENV: read, keep, change, send, read back, restart,
    verify; and put back what was there when the sensor does not say what was asked for."""
    args, out, ip = run.args, run.out, run.args.ip
    deadline = time.monotonic() + args.verify_timeout  # one limit for the whole run: the host stops it soon after
    wanted = {"ip": args.dest_ip, "data_port": args.data_port, "message_port": args.data_port, "status_port": args.data_port}
    out["wanted"] = {"dest": wanted}
    check_destination(args.dest_ip, ip)
    run.need_stopped(f"reading a Seyond's destination uses its command port (TCP {PORTS['command']}), a control session, which")
    reader = Reader(run)
    out["identity"] = identity = identify(reader, ip)
    state = state_of(run, reader, ip, ("ptp", "dest"))
    out["before"] = public(state)
    try:
        original = reader.pcs_env(ip)
    except NoFile as exc:
        whole(run, "dest", [("dest", f"the sensor does not give its file PCS_ENV, where a Seyond keeps its destination: {exc}")])
    state["dest"]["file"] = kept = parse_pcs_env(original)
    out["before"] = public(state)
    in_file = [name for name in wanted if kept[name] != str(wanted[name])]
    out["changed"] = [f"dest.{name}" for name in wanted if name in in_file or state["dest"].get(name) != wanted[name]]
    if not {"dest.ip", "dest.data_port"} & set(out["changed"]):  # what was asked for; the other two ports alone are no reason to restart
        out["changed"], out["after"], out["verified"], out["answers_at"] = [], public(state), True, ip
        if in_file:
            run.warn(f"the sensor's message and status ports ({kept['message_port']}, {kept['status_port']}) are not the data port; they are left as they are")
        raise Stop("unchanged", "dest is already as asked, in the sensor's file PCS_ENV and in what it says now; nothing was sent")
    if state["time"]["source"] == "host":
        run.warn(HOST_CLOCK)
    if args.dry_run:
        raise Stop("changes", f"would change {', '.join(out['changed'])}: "
                   + ("write the sensor's file PCS_ENV and restart it" if in_file else "restart the sensor, whose file PCS_ENV already says so"))
    if args.verify_timeout < RESTART:
        raise Stop("refused", f"the sensor has to restart, which takes up to {RESTART:g} s, and --verify-timeout is {args.verify_timeout:g} s: "
                   "it could not be verified, or put back; nothing was sent")
    up, content = uptime(reader, ip), edit_pcs_env(original, wanted)
    if [parse_pcs_env(content)[name] for name in wanted] != [str(value) for value in wanted.values()]:
        raise RuntimeError("the changed PCS_ENV does not say what was asked for; nothing was sent")
    writer = Writer(run)
    if in_file:
        # Said before anything is sent, whatever comes: the host's record keeps a step's warnings, not its `before`.
        run.warn(f"the sensor's file PCS_ENV had, before this: {'; '.join(kept['lines'])}")
        send_pcs_env(run, reader, writer, original, content)
    writer.reboot(ip)
    out["reboot"] = "sent"

    def as_asked(now: dict) -> bool:
        try:
            return not differing("dest", wanted, now["dest"]) and reader.pcs_env(ip, POLL_TIMEOUT) == content
        except NoFile:  # a sensor that still boots may answer the file command with a text: look again
            return False

    after, restarted, good = after_restart(run, reader, identity["serial"], up, deadline, as_asked)
    out["after"], out["verified"], out["answers_at"] = public(after), bool(good), ip if after is not None else None
    if good:
        if not restarted:
            run.warn("the sensor says the new destination, and its restart was not seen")
        raise Stop("set", f"{', '.join(out['changed'])} set in the sensor's file PCS_ENV and read back after a restart")
    says = f"{after['dest']['ip']}, data port {after['dest']['data_port']}" if after is not None else ""
    if good is None:
        raise Stop("unverified", f"the sensor was told to restart{' with the new file PCS_ENV' if in_file else ''} and "
                   + (f"says {says}" if after is not None else "does not answer") + f" after {args.verify_timeout:g} s; read it again with "
                   "get-net in a minute")
    if not in_file:
        raise Stop("failed", f"the sensor's file PCS_ENV already had the destination asked for; it was restarted and says {says}")
    writer.put_pcs_env(ip, original)
    if file_now(reader, ip) != original:
        raise Stop("failed", f"the sensor restarted and says {says}, not what was asked for, and its file PCS_ENV could not be put back: "
                   "it still has the new one; what it had is in the warnings")
    up = uptime_or_none(reader, ip)
    writer.reboot(ip)
    after, restarted, _ = after_restart(run, reader, identity["serial"], up, deadline, lambda now: True)
    out["after"], out["answers_at"] = public(after) if restarted else None, ip if after is not None and restarted else None
    raise Stop("failed", f"the sensor restarted and said {says}, not what was asked for; the file PCS_ENV it had was put back, read back, and "
               + ("the sensor restarted with it" if out["answers_at"] else "the sensor told to restart; it was not seen back yet"))


def uptime_or_none(reader: Reader, ip: str):
    try:
        return uptime(reader, ip)
    except NoAnswer:
        return None


def send_pcs_env(run: Run, reader: Reader, writer: Writer, original: bytes, content: bytes) -> None:
    """Send `content` and read it back: returns only when the sensor has exactly that. Ends the run
    otherwise, with no restart, and with the file it had when that can be done."""
    ip, out = run.args.ip, run.out
    reply = writer.put_pcs_env(ip, content)
    now = file_now(reader, ip)
    if now == content:
        return
    out["verified"] = False
    if now is None:
        raise Stop("unverified", "the file PCS_ENV was sent and could not be read back; the sensor was not restarted and sends as before "
                   "until it is; what the file had is in the warnings")
    if now == original and reply[:4] == INVALID.encode()[:4]:
        out.pop("_wrote")  # it does not know the command: nothing was changed
        out["changed"] = []
        whole(run, "dest", [("dest", f"the sensor does not take {FILE_WRITE}, which its maker's tool sends")])
    if now != original:
        writer.put_pcs_env(ip, original)
        if file_now(reader, ip) != original:
            raise Stop("failed", "the sensor's file PCS_ENV is not what was sent, and what it had could not be put back; it was not "
                       "restarted: put the file right before it is; what it had is in the warnings")
    out["after"], out["answers_at"] = out["before"], ip
    raise Stop("failed", "the sensor did not keep the file PCS_ENV that was sent"
               + ("" if now == original else "; the one it had was put back") + "; it was not restarted and sends as before")


def net_differs(wanted: dict, have: dict) -> list:
    """As differing(), with no gateway (null) and 0.0.0.0 being the same."""
    have = {**have, "gateway": have.get("gateway") or "0.0.0.0"}
    return differing("net", wanted, have)


def set_net(run: Run) -> None:
    args, out, old, new = run.args, run.out, run.args.ip, run.args.new_ip
    wanted = {"ip": new, "netmask": args.netmask, "gateway": args.gateway}
    run.need_stopped(f"reading a Seyond's address uses its command port (TCP {PORTS['command']}), a control session, which")
    reader = Reader(run)
    out["identity"] = identity = identify(reader, old)
    state = state_of(run, reader, old, ("net",))
    out["before"], out["wanted"] = public(state), {"net": wanted}
    if not state["net"]["_read"] and new == old:
        raise Stop("refused", "the sensor's reply to get_network was not understood, so its netmask and gateway cannot be compared "
                   "with the ones asked for, and its address is not to change; nothing was sent")
    out["changed"] = net_differs(wanted, state["net"]) if state["net"]["_read"] else ["net.ip", "net.netmask", "net.gateway"]
    if not out["changed"]:
        out["after"], out["verified"], out["answers_at"] = public(state), True, old
        raise Stop("unchanged", "net is already as asked; nothing was sent")
    check_new_address(new, args.netmask, args.gateway)
    if new.split(".")[0] in ("0", "255"):  # handle_set_network: "IP cannot start with 0", "... with 255"
        raise Stop("refused", f"{new} is not an address the sensor takes (its first number is 0 or 255); nothing was sent")
    if new != old:
        try:
            other = identify(reader, new, POLL_TIMEOUT)
        except NoAnswer:
            other = None
        if other is not None:
            raise Stop("refused", f"a Seyond already answers at {new} (serial number {other['serial']}): two sensors would share "
                       "the address; nothing was sent")
    if args.dry_run:
        raise Stop("changes", f"would change {', '.join(out['changed'])}")
    writer = Writer(run)
    if not writer.set_network(old, new, args.netmask, args.gateway):
        out.pop("_wrote")  # the sensor refused both forms as unknown commands: nothing was changed
        whole(run, "net", [("net", "the sensor answers 'Invalid command' to both forms of set_network that the vendor's tool sends")])

    def read(ip: str):
        """(identity, state) of what answers at `ip` now, or None."""
        try:
            who = identify(reader, ip, POLL_TIMEOUT)
            return who, state_of(run, reader, ip, ("net",), POLL_TIMEOUT)
        except NoAnswer:
            return None

    deadline, polls, last, at = time.monotonic() + args.verify_timeout, 0, None, None
    while True:
        polls += 1
        got = read(new)
        if got is not None and new != old and got[0]["serial"] != identity["serial"]:
            raise Stop("failed", f"another sensor answers at {new} (serial number {got[0]['serial']}, not {identity['serial']}); "
                       f"the address was sent to the sensor at {old}")
        if got is not None:
            last, at = got[1], new
            if got[1]["net"]["_read"] and not net_differs(wanted, got[1]["net"]):
                out["after"], out["verified"], out["answers_at"] = public(got[1]), True, new
                if "net.ip" not in out["changed"]:
                    run.warn("whether the sensor uses a new netmask or gateway before its next restart is not known")
                raise Stop("set", f"{', '.join(out['changed'])} set and read back at {new}")
            if not got[1]["net"]["_read"] and new != old:
                # The same sensor answers at the new address: that proves the address, and nothing more can be read.
                out["after"], out["verified"], out["answers_at"] = public(got[1]), True, new
                run.warn(f"the address is proven by the same sensor (serial number {identity['serial']}) answering at {new}; "
                         "its netmask and gateway could not be read back")
                raise Stop("set", f"net.ip set: the sensor answers at {new}; its netmask and gateway could not be read back")
        elif new != old:
            there = read(old)
            if there is not None and there[0]["serial"] == identity["serial"]:
                last, at = there[1], old
                stored = there[1]["net"]["_read"] and not net_differs(wanted, there[1]["net"])
                if stored and polls >= 3 and out["reboot"] == "none":  # stored and, after a moment, still not taken
                    if args.no_reboot:
                        out["reboot"], out["after"], out["verified"], out["answers_at"] = "needed", public(last), False, old
                        raise Stop("unverified", f"the sensor has stored the new address and still answers at {old}: it takes it at its next restart (--no-reboot)")
                    writer.reboot(old)
                    out["reboot"] = "sent"
                elif not stored and there[1]["net"]["_read"] and polls >= 3 and out["reboot"] == "none":
                    out["after"], out["verified"], out["answers_at"] = public(last), False, old
                    raise Stop("failed", f"the sensor took set_network (its reply: {writer.reply[:80]!r}) and still reports its old settings at {old}")
            else:
                at = None
        else:
            at = None  # the address is not to change, and the sensor does not answer now
        if polls >= 3 and got is not None and new == old and got[1]["net"]["_read"]:
            out["after"], out["verified"], out["answers_at"] = public(last), False, old
            raise Stop("failed", f"the sensor took set_network (its reply: {writer.reply[:80]!r}) and still reports its old settings")
        if time.monotonic() + PAUSE > deadline:
            break
        time.sleep(PAUSE)
    out["after"], out["verified"], out["answers_at"] = public(last) if at is not None else None, False, at
    raise Stop("unverified", f"set_network was sent, and the sensor did not answer with the new values at {new} within {args.verify_timeout:g} s"
               + (f"; it answers at {at}" if at else "; it answers at neither address" if new != old else "; it does not answer")
               + ("; a restart was sent" if out["reboot"] == "sent" else ""))


def set_ptp(run: Run) -> None:
    args, ip = run.args, run.args.ip
    cannot = []
    if args.transport != "UDPv4":
        cannot.append(("ptp.transport", "a Seyond's 1588 client is UDP/IPv4; L2 exists only as gPTP (802.1AS), which no 1588v2 grandmaster speaks"))
    if args.delay_mechanism != "E2E":
        cannot.append(("ptp.delay_mechanism", "a Seyond's 1588 client is end-to-end; peer-to-peer exists only as gPTP (802.1AS)"))
    if cannot:
        whole(run, "ptp", cannot)
    run.need_stopped(f"reading a Seyond's [time] settings uses its command port (TCP {PORTS['command']}), a control session, which")
    reader = Reader(run)
    run.out["identity"] = identity = identify(reader, ip)
    state = state_of(run, reader, ip, ("ptp",))
    have, model, wanted = state["ptp"], letter(identity), {}
    if have["ptp_automotive"] is None and have["time_stamping"] is None:
        run.out["before"] = public(state)
        whole(run, "ptp", [("ptp", "the sensor's [time] settings have neither ptp_automotive nor time_stamping")])
    if have["ptp_automotive"] is not None:
        wanted["ptp_automotive"] = 0
    if model not in TIME_STAMPING:
        run.warn(f"the model {identity['model']!r} is not one whose time_stamping is known (h, w, l): it is left as it is ({have['time_stamping']})")
    elif have["time_stamping"] is None:
        run.warn("the sensor's [time] settings have no time_stamping: it is not set")
    else:
        wanted["time_stamping"] = TIME_STAMPING[model]
    # Said only when another value than the sensor's is asked for.
    if args.domain != 0:
        run.cannot("ptp.domain", f"a Seyond's 1588 client uses domain 0 and no setting for another is known; {args.domain} was asked for")
    if model in TIMESCALE and args.timescale != TIMESCALE[model]:
        run.cannot("ptp.timescale", f"model {model!r} takes the time on the wire to be {TIMESCALE[model]}; the timescale is the grandmaster's, "
                                    f"not a sensor setting, and {args.timescale} was asked for")
    if state["time"]["source"] is not None or any(have.get(key) is not None for key in SOURCE_KEYS.values()):
        # The clock source: the other sources off first, then PTP on (the order set_time writes in).
        for source, key in SOURCE_KEYS.items():
            if source != "ptp" and have.get(key) is not None:
                wanted[key] = 0
        wanted[SOURCE_KEYS["ptp"]] = 1
    elif have["clock_source"] != "ptp":
        run.warn(f"the sensor says its time source is {have['time_source'] or 'not known'}; its [time] settings have no key that "
                 "chooses it, and the two [time] settings are what its PTP client needs to follow a 1588 grandmaster")
    changed = settle(run, "ptp", wanted, state)
    writer = Writer(run)
    for name in changed:
        key = name.split(".", 1)[1]
        writer.set_time(ip, key, wanted[key])

    def read():
        try:
            return state_of(run, reader, ip, ("ptp",), POLL_TIMEOUT)
        except NoAnswer:
            return None
    after, good = await_state(time.monotonic() + args.verify_timeout, read, lambda s: not differing("ptp", wanted, s["ptp"]))
    finish(run, "ptp", wanted, after, good, ip if after is not None else None)


def set_time(run: Run) -> None:
    """The clock source: host, NTP from --ntp-server, or PTP (its other settings are set-ptp's)."""
    args, ip, out = run.args, run.args.ip, run.out
    run.need_stopped(f"reading a Seyond's [time] settings uses its command port (TCP {PORTS['command']}), a control session, which")
    reader = Reader(run)
    out["identity"] = identify(reader, ip)
    state = state_of(run, reader, ip, ("ptp",))
    have = state["time"]
    if all(have.get(key) is None for key in SOURCE_KEYS.values()):
        out["before"] = public(state)
        whole(run, "time", [("time.source", "the sensor's [time] settings have none of ptp_en, ntp_en, gps_pps_en")])
    wanted = {key: 0 for source, key in SOURCE_KEYS.items() if source != args.source and have.get(key) is not None}
    if args.source == "ntp":
        wanted["ntp_server"] = args.ntp_server
    if args.source != "host":
        wanted[SOURCE_KEYS[args.source]] = 1
    wanted["source"] = args.source
    if args.source == "host":
        run.warn(HOST_CLOCK)
    if args.source == "ptp":
        run.warn("the PTP client's own settings (ptp_automotive, time_stamping) are set-ptp's; set-time only makes PTP the source")
    out["before"], out["wanted"] = public(state), {"time": wanted}
    out["changed"] = differing("time", wanted, have)
    if not out["changed"]:
        out["after"], out["verified"], out["answers_at"] = public(state), True, ip
        raise Stop("unchanged", "time is already as asked; nothing was sent")
    if args.dry_run:
        raise Stop("changes", f"would change {', '.join(out['changed'])}")
    writer = Writer(run)
    for name in out["changed"]:  # wanted's order: the others off, the server, the source on
        key = name.split(".", 1)[1]
        if key != "source":
            writer.set_time(ip, key, wanted[key])

    def read():
        try:
            return state_of(run, reader, ip, ("ptp",), POLL_TIMEOUT)
        except NoAnswer:
            return None
    after, good = await_state(time.monotonic() + args.verify_timeout, read, lambda s: not differing("time", wanted, s["time"]))
    if good and args.source == "ntp" and after["time"]["sync"] != "ntp-locked":
        locked, _ = await_state(time.monotonic() + min(args.verify_timeout, 30.0), read, lambda s: s["time"]["sync"] == "ntp-locked")
        after = locked or after
        if after["time"]["sync"] != "ntp-locked":
            run.warn(f"NTP is the source and the sensor is not locked to {args.ntp_server} yet (get_time_sync_type: "
                     f"{after['time']['sync'] or 'not said'}); check that the server answers on UDP 123")
    finish(run, "time", wanted, after, good, ip if after is not None else None)


def parse_set_time(argv: list) -> argparse.Namespace:
    """set-time's arguments: the common ones of interface version 1, and the source."""
    parser = _Parser(prog="sensor-tool set-time", add_help=False, allow_abbrev=False)
    parser.add_argument("--ip", type=ipv4, required=True)
    parser.add_argument("--model", default="")
    parser.add_argument("--dev-port", type=number(1, 65535), default=None)
    parser.add_argument("--timeout", type=seconds, default=5.0)
    parser.add_argument("--driver-stopped", action="store_true")
    parser.add_argument("--source", choices=tuple(("host", *SOURCE_KEYS)), required=True)
    parser.add_argument("--ntp-server", type=ipv4, default=None)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--verify-timeout", type=seconds, default=60.0)
    args = parser.parse_args(argv)
    if args.source == "gps":
        raise Stop("unsupported", "a GPS source needs a GPS receiver cabled to the sensor; set-time does not choose it; nothing was sent")
    if (args.source == "ntp") != (args.ntp_server is not None):
        raise Stop("refused", "usage: --ntp-server is needed with --source ntp, and only with it")
    args.command, args.writes = "set-time", not args.dry_run
    return args


def run_set_time(argv: list, sessions: Sessions, stdout=None) -> int:
    """run_tool for set-time, which is not a command of interface version 1: the same answer, the same rules."""
    out = blank(VENDOR)
    out["command"] = "set-time"
    try:
        args = parse_set_time(argv)
        out["ip"] = args.ip
        if args.writes and not args.driver_stopped:
            raise Stop("refused", "set-time writes to the sensor and needs --driver-stopped; nothing was sent")
        set_time(Run(args, out, sessions))
        raise RuntimeError("the command ended without an outcome")
    except Stop as stop:
        out["outcome"], out["message"] = stop.outcome, stop.message
    except NoAnswer as exc:
        out["outcome"], out["message"] = "unverified" if out.get("_wrote") else "no-answer", str(exc)
    except Exception as exc:  # noqa: BLE001 - the answer is always one JSON object
        out["outcome"] = "unverified" if out.get("_wrote") else "failed"
        out["message"] = f"{type(exc).__name__}: {exc}"
    out.pop("_wrote", None)
    out["exit_code"], out["sessions"] = EXIT[out["outcome"]], sessions.report()
    print(json.dumps(out), file=stdout or sys.stdout, flush=True)
    return out["exit_code"]


# ---- Seyond: the angle table (get-hv-table; not in interface version 1) -----------------------------
# check_hv_table and its constants are the same text as in docker/seyond_env.py, which checks the file
# again when a recording is replayed with it (RECORDING_METADATA); tests/unit/test_hv_table.py keeps
# the two equal.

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
# The table type each model letter of get_model sends (w Robin-W, l Robin-ELITE; others not known).
TABLE_BY_LETTER = {"w": 100, "l": 101}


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


def write_atomically(path: str, data: bytes) -> None:
    """`path` holds `data` (mode 0644) or is as it was: a temporary file beside it, then a rename."""
    folder = os.path.dirname(os.path.abspath(path))
    temporary = os.path.join(folder, f".{os.path.basename(path)}.{os.getpid()}.tmp")
    try:
        handle = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        with os.fdopen(handle, "wb") as out:
            out.write(data)
            out.flush()
            os.fsync(out.fileno())
        os.chmod(temporary, 0o644)  # whatever the umask
        os.replace(temporary, path)
    except BaseException:
        if os.path.lexists(temporary):
            os.unlink(temporary)
        raise


def parse_get_hv_table(argv: list) -> argparse.Namespace:
    parser = _Parser(prog="sensor-tool get-hv-table", add_help=False, allow_abbrev=False)
    parser.add_argument("--ip", type=ipv4, required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--model", default="")
    parser.add_argument("--dev-port", type=number(1, 65535), default=None)
    parser.add_argument("--timeout", type=seconds, default=5.0)
    parser.add_argument("--driver-stopped", action="store_true")  # accepted, not needed: HTTP only
    args = parser.parse_args(argv)
    folder = os.path.dirname(os.path.abspath(args.out))
    if not args.out or args.out.endswith("/") or os.path.isdir(args.out):
        raise Stop("refused", f"usage: --out {args.out!r} is a directory; give the file to write")
    if not os.path.isdir(folder):
        raise Stop("refused", f"--out {args.out!r}: the directory {folder} does not exist; nothing was asked")
    args.command, args.writes = "get-hv-table", False
    return args


def get_hv_table(run: Run, out: dict) -> None:
    args, ip = run.args, run.args.ip
    reader = Reader(run)
    identity = identify(reader, ip)
    out.update(model=identity["model"], fw=identity["firmware"])
    data = reader.table(ip)
    if data is None:
        raise NoAnswer(f"the Seyond at {ip} gave no angle table: http://{ip}:{PORTS['http']}/command/?get_{HTTP_TABLE} "
                       "did not answer 200")
    problem, facts = check_hv_table(data)
    out.update(bytes=facts["bytes"], sha256=facts["sha256"], table={k: facts.get(k) for k in ("type", "model", "version")})
    if problem:
        raise Stop("failed", f"the sensor's reply {problem}; nothing was written")
    wanted = TABLE_BY_LETTER.get(letter(identity))
    if wanted is not None and wanted != facts["type"]:
        run.warn(f"the sensor says model {identity['model']!r}, whose table is type {wanted}, and sent type {facts['type']}")
    write_atomically(args.out, data)
    out["ok"] = True
    raise Stop("reported", f"the angle table of the Seyond at {ip} ({facts['model']}, {facts['bytes']} bytes) written to {args.out}")


def run_get_hv_table(argv: list, sessions: Sessions, stdout=None) -> int:
    """get-hv-table: not a command of interface version 1. One JSON object: ok, out, bytes, sha256,
    model, fw, table (type, model, version), and outcome/exit_code/message as every command."""
    out = {"sensor_tool": INTERFACE, "vendor": VENDOR, "command": "get-hv-table", "ip": None, "ok": False, "outcome": None,
           "exit_code": None, "message": "", "out": None, "bytes": None, "sha256": None, "model": None, "fw": None,
           "table": None, "sessions": None, "warnings": []}
    try:
        args = parse_get_hv_table(argv)
        out["ip"], out["out"] = args.ip, args.out
        get_hv_table(Run(args, out, sessions), out)
        raise RuntimeError("the command ended without an outcome")
    except Stop as stop:
        out["outcome"], out["message"] = stop.outcome, stop.message
    except NoAnswer as exc:
        out["outcome"], out["message"] = "no-answer", str(exc)
    except Exception as exc:  # noqa: BLE001 - the answer is always one JSON object
        out["outcome"], out["message"] = "failed", f"{type(exc).__name__}: {exc}"
    out["ok"] = out["outcome"] == "reported"
    out["exit_code"], out["sessions"] = EXIT[out["outcome"]], sessions.report()
    print(json.dumps(out), file=stdout or sys.stdout, flush=True)
    return out["exit_code"]


HANDLERS = {"probe": probe, "get-net": get_net, "set-net": set_net, "set-dest": set_dest, "set-ptp": set_ptp}


def own_defaults(parser: argparse.ArgumentParser, command: str) -> None:
    """set-dest restarts the sensor, which takes longer than the interface's 60 s."""
    if command == "set-dest":
        parser.set_defaults(verify_timeout=DEST_TIMEOUT)


def main(argv=None, stdout=None) -> int:
    words = list(sys.argv[1:] if argv is None else argv)
    sessions = Sessions(("command",), ("http",))
    if words[:1] == ["set-time"]:
        return run_set_time(words[1:], sessions, stdout)
    if words[:1] == ["get-hv-table"]:
        return run_get_hv_table(words[1:], sessions, stdout)
    return run_tool(words, VENDOR, sessions, HANDLERS, own_defaults, stdout)


if __name__ == "__main__":
    sys.exit(main())
