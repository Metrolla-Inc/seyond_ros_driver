"""Unit tier: recording playback in the contract (RECORDING_FILE, RECORDING_FORMAT, RECORDING_LOOP;
RECORDING_METADATA, the angle table, is tests/unit/test_hv_table.py) and the start-up check of the pcap file against what the SDK's pcap
reader (seyond_sdk/src/sdk_client/stage_client_read_pcap.cpp) can read. Every pcap is built here.
"""

from __future__ import annotations

import json
import os
import re
import struct
import sys
from pathlib import Path

import pytest
import yaml

import seyond_env as s

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "docker" / "smoke"))
import fake_seyond as f  # noqa: E402

DIR = s.RECORDINGS_DIR
LIVE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}
REC = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w",
       "RECORDING_FILE": DIR + "a.pcap", "RECORDING_FORMAT": "pcap"}

LE_US, LE_NS = 0xA1B2C3D4, 0xA1B23C4D


@pytest.fixture(autouse=True)
def recordings(tmp_path, monkeypatch):
    root = tmp_path / "recordings"
    root.mkdir()
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(root) + "/")
    return root


def payload(n: int = 100) -> bytes:
    return bytes(range(256)) * (n // 256) + bytes(n % 256)


def udp_ip(port: int, data: bytes = b"x" * 64, proto: int = 17, frag: int = 0x4000,
           version: int = 4, tot_len: int | None = None) -> bytes:
    udp = struct.pack("!HHHH", 8010, port, 8 + len(data), 0) + data
    length = 20 + len(udp) if tot_len is None else tot_len
    return struct.pack("!BBHHHBBH4s4s", (version << 4) | 5, 0, length, 1, frag, 64, proto, 0,
                       bytes([172, 168, 1, 10]), bytes([172, 168, 1, 100])) + udp


def eth(ip: bytes, ether_type: int = 0x0800) -> bytes:
    return b"\2" * 6 + b"\4" * 6 + struct.pack("!H", ether_type) + ip


def vlan(ip: bytes, inner: int = 0x0800) -> bytes:
    return b"\2" * 6 + b"\4" * 6 + struct.pack("!HHH", 0x8100, 5, inner) + ip


def sll(ip: bytes, hatype: int = 1, protocol: int = 0x0800) -> bytes:
    return struct.pack("!HHH8sH", 0, hatype, 6, b"\4" * 8, protocol) + ip


def pcap(frames, magic: int = LE_US, linktype: int = 1, order: str = "<",
         caplens: dict[int, int] | None = None) -> bytes:
    out = struct.pack(order + "IHHiIII", magic, 2, 4, 0, 0, 65535, linktype)
    for n, frame in enumerate(frames):
        cap = (caplens or {}).get(n, len(frame))
        out += struct.pack(order + "IIII", 1767323045, n, cap, len(frame)) + frame[:cap]
    return out


def put(root: Path, data: bytes, name: str = "a.pcap") -> str:
    (root / name).write_bytes(data)
    return DIR + name


def inspect(root: Path, data: bytes, port: int = 8010, **kw):
    return s.inspect_recording(put(root, data), port, **kw)


def refused(e) -> list[str]:
    with pytest.raises(s.Refused) as exc:
        s.parse(e)
    return exc.value.problems


def lidar(e) -> dict:
    return yaml.safe_load(s.render(s.parse(e)))["lidars"][0]["lidar"]


GOOD = pcap([eth(udp_ip(8010))] * 3)


# ---------------------------------------------------------------- accepted, rendered


def test_recording_without_sensor_ip(recordings):
    put(recordings, GOOD)
    st = s.parse(REC)
    assert st.sensor_ip is None and st.recording.file == DIR + "a.pcap" and st.recording.loop is True
    li = lidar(REC)
    assert li["pcap_file"] == DIR + "a.pcap" and li["file_rewind"] == -1
    assert li["lidar_ip"] == "" and li["udp_port"] == 8010 and li["inno_pc_file"] == ""
    assert li["packet_rate"] == 10000 and li["continue_live"] is True


@pytest.mark.parametrize("loop,rewind", [(None, -1), ("1", -1), ("0", 0)])
def test_loop(recordings, loop, rewind):
    put(recordings, GOOD)
    e = dict(REC, **({"RECORDING_LOOP": loop} if loop else {}))
    assert lidar(e)["file_rewind"] == rewind


@pytest.mark.parametrize("fmt", ["pcap", "PCAP", "Pcap"])
def test_format_any_case(recordings, fmt):
    put(recordings, GOOD)
    assert s.parse(dict(REC, RECORDING_FORMAT=fmt)).recording.format == "pcap"


def test_same_topic_frame_namespace_as_live(recordings):
    put(recordings, GOOD)
    common = {"SENSOR_ID": "west", "FRAME_ID": "seyond_west", "POINTCLOUD_TOPIC": "/iv_points",
              "DATA_PORT": "8010"}
    live = lidar(dict(LIVE, **common))
    rec = lidar(dict(REC, SENSOR_IP="172.168.1.10", **common))
    assert {k for k in live if k not in rec or live[k] != rec[k]} == {"pcap_file", "file_rewind", "time_source"}
    assert "time_source" not in rec  # a recording keeps its recorded time (RECORDING_STAMPS decides)
    assert s.node_argv(s.parse(dict(LIVE, **common))) == s.node_argv(s.parse(dict(REC, **common)))


def test_sensor_ip_is_optional_only_with_a_recording(recordings):
    put(recordings, GOOD)
    no_ip = {k: v for k, v in LIVE.items() if k != "SENSOR_IP"}
    assert any(p.startswith("SENSOR_IP is not set") for p in refused(no_ip))
    s.parse(dict(REC, HOST_IP="172.168.1.100/24"))  # no sensor to check the subnet against
    assert any(p.startswith("SENSOR_IP=") for p in refused(dict(REC, SENSOR_IP="x")))


def test_data_port_selects_the_packets(recordings):
    put(recordings, pcap([eth(udp_ip(8011))]))
    assert lidar(dict(REC, DATA_PORT="8011"))["udp_port"] == 8011


def test_live_render_unchanged_by_the_feature():
    li = lidar(LIVE)
    assert li["pcap_file"] == "" and li["file_rewind"] == 0 and li["lidar_ip"] == "172.168.1.10"


# ---------------------------------------------------------------- refused variables


@pytest.mark.parametrize("path", [
    "a.pcap", "/tmp/a.pcap", DIR, DIR + "../a.pcap", DIR + "x/../a.pcap", DIR + "./a.pcap",
    DIR + "a b.pcap", DIR + "a.pcap/", DIR + "x//a.pcap", "/var/lib/metrolla/recordingsx/a.pcap",
    DIR + "a\n.pcap", DIR + "ä.pcap",
])
def test_bad_paths(path):
    problems = refused(dict(REC, RECORDING_FILE=path))
    assert any(p.startswith("RECORDING_FILE=") and "not a recording path" in p for p in problems), problems


def test_path_too_long():
    path = DIR + "a" * (s.MAX_RECORDING_PATH - len(DIR) + 1)
    assert any("characters long" in p for p in refused(dict(REC, RECORDING_FILE=path)))


def test_path_at_the_limit_is_accepted(recordings):
    name = "a" * (s.MAX_RECORDING_PATH - len(DIR))
    put(recordings, GOOD, name)
    s.parse(dict(REC, RECORDING_FILE=DIR + name))


def test_pcapng_format_refused_by_name():
    problems = refused(dict(REC, RECORDING_FORMAT="pcapng"))
    assert any("editcap -F pcap" in p and p.startswith("RECORDING_FORMAT='pcapng'") for p in problems)


@pytest.mark.parametrize("fmt", ["inno_pc", "bag", "pcap ", "rosbag"])
def test_unknown_format(fmt):
    assert any(p.startswith("RECORDING_FORMAT=") for p in refused(dict(REC, RECORDING_FORMAT=fmt)))


def test_format_required_with_a_file():
    e = dict(REC)
    del e["RECORDING_FORMAT"]
    assert "RECORDING_FORMAT is not set; accepted with RECORDING_FILE: pcap" in refused(e)


@pytest.mark.parametrize("name,value", [("RECORDING_FORMAT", "pcap"), ("RECORDING_LOOP", "1"),
                                        ("RECORDING_LOOP", "0")])
def test_recording_settings_without_a_file(name, value):
    problems = refused(dict(LIVE, **{name: value}))
    assert problems == [f"{name}='{value}' is set without RECORDING_FILE; accepted: unset, or "
                        "together with RECORDING_FILE"]


@pytest.mark.parametrize("value", ["yes", "true", "2", "01", "on", "-1"])
def test_bad_loop(value):
    assert any(p.startswith("RECORDING_LOOP=") for p in refused(dict(REC, RECORDING_LOOP=value)))


@pytest.mark.parametrize("name", ["RECORDING_FILE", "RECORDING_FORMAT", "RECORDING_LOOP", "RECORDING_METADATA"])
def test_empty_values(name):
    assert any(p.startswith(f"{name} is set but empty") for p in refused(dict(REC, **{name: ""})))


@pytest.mark.parametrize("name,hint", [("RECORDING_FILES", "RECORDING_FILE"), ("RECORDING_LOOPS", "RECORDING_LOOP"),
                                       ("RECORDING_PATH", None), ("RECORDING_RATE", None)])
def test_recording_prefix_is_strict(name, hint):
    problems = refused(dict(LIVE, **{name: "x"}))
    match = [p for p in problems if p.startswith(f"{name} is not a variable this image knows")]
    assert match, problems
    if hint:
        assert f"did you mean {hint}?" in match[0]
    assert "RECORDING_METADATA" in match[0]  # accepted since the angle table (it was refused before)


def test_bad_data_port_skips_the_file_check(recordings):
    put(recordings, GOOD)
    problems = refused(dict(REC, DATA_PORT="1"))
    assert len(problems) == 1 and problems[0].startswith("DATA_PORT=")


# ---------------------------------------------------------------- the file


def test_good_file_facts(recordings):
    problems, facts = inspect(recordings, GOOD)
    assert problems == []
    assert facts == {"linktype": "1 (EN10MB)", "timestamps": "microsecond", "scanned_packets": 3,
                     "scanned_whole_file": True, "udp_packets_to_data_port": 3, "data_type": None,
                     "packet_types": {}}


def test_nanosecond_pcap_is_read(recordings):
    """The SDK never reads the records' timestamps (it paces by the packets' ts_start_us)."""
    problems, facts = inspect(recordings, pcap([eth(udp_ip(8010))], magic=LE_NS))
    assert problems == [] and facts["timestamps"] == "nanosecond"


@pytest.mark.parametrize("magic", [LE_US, LE_NS])
def test_big_endian_refused(recordings, magic):
    problems, _ = inspect(recordings, pcap([eth(udp_ip(8010))], magic=magic, order=">"))
    assert len(problems) == 1 and "big-endian" in problems[0] and "editcap -F pcap" in problems[0]


def test_pcapng_file_refused(recordings):
    data = f.pcapng_file(list(f.frames(1, 1, 2)), 8010)
    problems, _ = inspect(recordings, data)
    assert problems == [f"RECORDING_FILE='{DIR}a.pcap' is a pcapng file; the driver reads classic "
                        "pcap only. Convert on the host: editcap -F pcap IN.pcapng OUT.pcap"]


def test_modified_pcap_refused(recordings):
    problems, _ = inspect(recordings, pcap([eth(udp_ip(8010))], magic=0xA1B2CD34))
    assert "modified (Kuznetzov)" in problems[0]


@pytest.mark.parametrize("data,needle", [
    (b"", "starts empty"), (b"hello world, not a pcap at all", "starts 68 65 6c 6c"),
    (struct.pack("<I", LE_US) + b"\0" * 10, "shorter than a pcap header (14 of 24 bytes)"),
])
def test_not_pcap(recordings, data, needle):
    problems, _ = inspect(recordings, data)
    assert len(problems) == 1 and needle in problems[0], problems


@pytest.mark.parametrize("linktype", [0, 101, 276, 1 | (1 << 28), 113 << 8])
def test_link_types_the_sdk_cannot_read(recordings, linktype):
    problems, _ = inspect(recordings, pcap([eth(udp_ip(8010))], linktype=linktype))
    assert problems and f"has link type {linktype};" in problems[0]


def test_linux_cooked_capture(recordings):
    problems, facts = inspect(recordings, pcap([sll(udp_ip(8010)), sll(udp_ip(8010), hatype=772),
                                                sll(udp_ip(8010), protocol=0x86DD)], linktype=113))
    assert problems == [] and facts["udp_packets_to_data_port"] == 1 and facts["linktype"] == "113 (LINUX_SLL)"


def test_one_vlan_tag(recordings):
    _, facts = inspect(recordings, pcap([vlan(udp_ip(8010)), vlan(udp_ip(8010), inner=0x86DD)]))
    assert facts["udp_packets_to_data_port"] == 1


def test_what_the_sdk_skips_is_not_counted(recordings):
    frames = [eth(udp_ip(8010), ether_type=0x0806), eth(udp_ip(8010, version=6)),
              eth(udp_ip(8010, proto=6)), eth(b"\x45"), b"\0" * 5,
              eth(udp_ip(8010, frag=0x0010))]  # a later fragment: no UDP header, no port
    problems, facts = inspect(recordings, pcap(frames))
    assert facts["udp_packets_to_data_port"] == 0 and facts["scanned_packets"] == 6
    assert "no UDP/IPv4 packet to DATA_PORT 8010" in problems[0]


def test_wrong_port_names_the_ports_most_common_first(recordings):
    frames = [eth(udp_ip(2368))] * 5 + [eth(udp_ip(7502))] * 9 + [eth(udp_ip(8011))]
    problems, _ = inspect(recordings, pcap(frames))
    assert problems == [f"RECORDING_FILE='{DIR}a.pcap' has no UDP/IPv4 packet to DATA_PORT 8010 (15 "
                        "packets read); the UDP destination ports it holds: 7502 (9 packets), 2368 (5 "
                        "packets), 8011 (1 packets). Accepted: set DATA_PORT to the port the sensor "
                        "sent its data to"]


def test_no_udp_at_all(recordings):
    problems, _ = inspect(recordings, pcap([eth(udp_ip(8010, proto=6))]))
    assert "it holds no UDP/IPv4 packets at all" in problems[0]


def test_header_only(recordings):
    problems, facts = inspect(recordings, pcap([]))
    assert "(0 packets read)" in problems[0] and facts["scanned_packets"] == 0


def test_record_larger_than_the_sdk_buffer(recordings):
    big = eth(udp_ip(8010)) + b"\0" * 65536  # e.g. a jumbo frame's padding, or a damaged file
    problems, _ = inspect(recordings, pcap([eth(udp_ip(8010)), big]))
    assert f"record 2 is {len(big)} bytes long" in problems[0] and "65536" in problems[0]


def test_cut_short_data_packets_refused(recordings):
    frame = eth(udp_ip(8010, data=b"\0" * 1000))
    problems, _ = inspect(recordings, pcap([frame, frame], caplens={1: 200}))
    assert "1 of 2 packets to DATA_PORT 8010" in problems[0] and "tcpdump -s 0" in problems[0]


def test_cut_off_last_record_is_the_end(recordings):
    data = pcap([eth(udp_ip(8010))] * 2)
    problems, facts = inspect(recordings, data[:-10])
    assert problems == [] and facts["scanned_packets"] == 1


def test_scan_is_bounded(recordings):
    frames = [eth(udp_ip(2368, data=b"\0" * 1000))] * 3000 + [eth(udp_ip(8010))]
    problems, facts = inspect(recordings, pcap(frames), limit=2 * 1024 * 1024)
    assert "in its first 2 MiB" in problems[0] and facts["scanned_whole_file"] is False
    assert facts["scanned_packets"] < 3000
    assert inspect(recordings, pcap(frames))[0] == []


def test_missing_file(recordings):
    problems, _ = s.inspect_recording(DIR + "none.pcap", 8010)
    assert "does not exist" in problems[0]


def test_directory(recordings):
    (recordings / "d.pcap").mkdir()
    assert "not a regular file" in s.inspect_recording(DIR + "d.pcap", 8010)[0][0]


def test_link_out_of_the_directory(recordings, tmp_path):
    outside = tmp_path / "outside.pcap"
    outside.write_bytes(GOOD)
    (recordings / "l.pcap").symlink_to(outside)
    assert "is a link out of" in s.inspect_recording(DIR + "l.pcap", 8010)[0][0]
    (recordings / "dangling.pcap").symlink_to(recordings / "gone.pcap")
    assert s.inspect_recording(DIR + "dangling.pcap", 8010)[0]


def test_link_inside_the_directory(recordings):
    put(recordings, GOOD, "real.pcap")
    (recordings / "today.pcap").symlink_to(recordings / "real.pcap")
    assert s.inspect_recording(DIR + "today.pcap", 8010)[0] == []


@pytest.mark.skipif(os.getuid() == 0, reason="root reads any file")
def test_unreadable(recordings):
    path = put(recordings, GOOD)
    (recordings / "a.pcap").chmod(0)
    problems, _ = s.inspect_recording(path, 8010)
    assert "cannot be read (Permission denied)" in problems[0] and f"uid {os.getuid()}" in problems[0]


def test_file_problems_come_with_the_other_problems(recordings):
    problems = refused(dict(REC, RECORDING_FILE=DIR + "none.pcap", TIME_MODE="tai"))
    assert [p.split("=")[0] for p in problems] == ["TIME_MODE", "RECORDING_FILE"]


def test_fake_sensor_pcap_passes_the_check(recordings):
    data = f.pcap_file(list(f.frames(2, 2, 10)), 8010)
    problems, facts = inspect(recordings, data)
    assert problems == [] and facts["udp_packets_to_data_port"] == 4
    assert inspect(recordings, data, port=8011)[0]


# ---------------------------------------------------------------- check, run


def test_check_json_reports_recording_mode(recordings, capsys):
    put(recordings, GOOD)
    assert s.main(["check", "--json"], dict(REC, RECORDING_LOOP="0")) == 0
    j = json.loads(capsys.readouterr().out)
    assert j["recording"] == {"file": DIR + "a.pcap", "format": "pcap", "loop": False, "stamps": "now",
                              "state_file": None, "linktype": "1 (EN10MB)", "timestamps": "microsecond",
                              "scanned_packets": 3, "scanned_whole_file": True,
                              "udp_packets_to_data_port": 3, "data_type": None, "packet_types": {},
                              "hv_table": None}
    assert j["lidar"]["pcap_file"] == DIR + "a.pcap" and j["lidar"]["file_rewind"] == 0
    assert yaml.safe_load(j["config_yaml"])["lidars"][0]["lidar"] == j["lidar"]
    assert j["sources"]["RECORDING_FILE"] == "env" and j["sources"]["RECORDING_LOOP"] == "env"


def test_check_json_live_has_no_recording(capsys):
    assert s.main(["check", "--json"], LIVE) == 0
    assert json.loads(capsys.readouterr().out)["recording"] is None


def test_check_text(recordings, capsys):
    put(recordings, GOOD)
    assert s.main(["check"], REC) == 0
    out = capsys.readouterr().out
    assert f"# RECORDING_FILE {DIR}a.pcap (pcap, in a loop): played instead of a sensor" in out


def test_check_refuses_a_bad_file_with_one_line(recordings, capsys):
    put(recordings, f.pcapng_file(list(f.frames(1, 1, 2)), 8010))
    assert s.main(["check"], REC) == 1
    err = capsys.readouterr().err.splitlines()
    assert len(err) == 1 and err[0].startswith(f"seyond-driver: refusing to start: RECORDING_FILE='{DIR}a.pcap'")


def test_run_execs_the_driver_with_the_file(recordings, monkeypatch, tmp_path, capsys):
    put(recordings, GOOD)
    calls = []
    monkeypatch.setattr(s.os, "execve", lambda path, argv, envp: calls.append(argv))
    e = dict(REC, SEYOND_RUN_DIR=str(tmp_path / "run"), ROS_HOME=str(tmp_path / "ros"))
    s.main(["run"], e)
    assert len(calls) == 1
    text = (tmp_path / "run" / "config.yaml").read_text()
    assert f'pcap_file: "{DIR}a.pcap"' in text and "file_rewind: -1" in text
    assert f"recording {DIR}a.pcap (pcap, loop), data port 8010, no sensor contacted" in capsys.readouterr().err


def test_run_never_execs_with_a_missing_file(monkeypatch, tmp_path):
    """The SDK retries a file it cannot open at once and for ever (PcapInput::read_data returns -1,
    StageClientRead::process_job_ loops): the contract refuses before the driver starts."""
    monkeypatch.setattr(s.os, "execve", lambda *a: pytest.fail("must not exec"))
    assert s.main(["run"], dict(REC, SEYOND_RUN_DIR=str(tmp_path))) == 1


# ── RECORDING_STAMPS (Lane 2, 2 Dec 2026: demo units judge clouds by stamp age) ─────────────────


def test_recording_stamps_default_to_host_time(recordings):
    put(recordings, GOOD)
    lidar = yaml.safe_load(s.render(s.parse(REC)))["lidars"][0]["lidar"]
    assert lidar["stamp_host_time"] is True


@pytest.mark.parametrize("value, host", [("now", True), ("NOW", True), ("recorded", False)])
def test_recording_stamps_values(recordings, value, host):
    put(recordings, GOOD)
    settings = s.parse(dict(REC, RECORDING_STAMPS=value))
    assert settings.recording.stamps == value.lower()
    assert yaml.safe_load(s.render(settings))["lidars"][0]["lidar"]["stamp_host_time"] is host


@pytest.mark.parametrize("value", ["host", "sensor", "1", " now"])
def test_recording_stamps_refuses_other_values(recordings, value):
    put(recordings, GOOD)
    with pytest.raises(s.Refused) as e:
        s.parse(dict(REC, RECORDING_STAMPS=value))
    assert any(p.startswith("RECORDING_STAMPS=") and "now or recorded" in p for p in e.value.problems)


def test_recording_stamps_without_a_file_is_refused():
    with pytest.raises(s.Refused) as e:
        s.parse(dict(LIVE, RECORDING_STAMPS="now"))
    assert any("RECORDING_STAMPS" in p and "without RECORDING_FILE" in p for p in e.value.problems)


def test_a_live_render_has_no_stamp_key():
    assert "stamp_host_time" not in s.render(s.parse(LIVE))


# ── RECORDING_STATE_FILE (v1.0.4-metrolla.4): the Hesai image's rule, keys and atomic write ──────

STATE = s.STATE_DIR


@pytest.fixture
def state_dir(monkeypatch, tmp_path):
    directory = tmp_path / "state"
    directory.mkdir()
    monkeypatch.setattr(s, "STATE_FS_ROOT", str(directory) + "/")
    return directory


def test_state_file_rule_is_the_hesai_images():
    """The host renders one rule for every vendor: the same directory, name rule and start-time
    variable as HesaiLidar_ROS_2.0 docker/hesai_env.py (STATE_DIR, _STATE_RE, STARTED_AT_ENV at da2a17c)."""
    assert s.STATE_DIR == "/run/metrolla/recording-state/"
    assert s._STATE_RE.pattern == re.escape("/run/metrolla/recording-state/") + r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,122}\.json"
    assert s.STARTED_AT_ENV == "METROLLA_RECORDING_STARTED_AT"


def test_state_file_accepted_and_rendered(recordings):
    put(recordings, GOOD)
    st = s.parse(dict(REC, RECORDING_STATE_FILE=STATE + "west.json"))
    assert st.recording.state_file == STATE + "west.json"
    text = s.render(st)
    assert yaml.safe_load(text)["lidars"][0]["lidar"]["recording_state_file"] == STATE + "west.json"
    assert f"# RECORDING_STATE_FILE {STATE}west.json: playback state (playing/ended, loops_done)" in text
    # Unset: no key, no header line (the recording goldens are unchanged).
    plain = s.render(s.parse(REC))
    assert "recording_state_file" not in plain and "RECORDING_STATE_FILE" not in plain
    assert s.parse(REC).recording.state_file is None
    # The node's argv is unchanged: the key is in the rendered file.
    assert s.node_argv(st) == s.node_argv(s.parse(REC))


def test_state_file_refused_without_a_recording():
    with pytest.raises(s.Refused) as e:
        s.parse(dict(LIVE, RECORDING_STATE_FILE=STATE + "west.json"))
    (problem,) = e.value.problems
    assert problem.startswith("RECORDING_STATE_FILE=") and "without RECORDING_FILE" in problem


@pytest.mark.parametrize("value", [
    "west.json", "/run/metrolla/recording-state/west", "/run/metrolla/recording-state/west.txt",
    "/run/metrolla/recording-state/.json", "/run/metrolla/recording-state/../west.json",
    "/run/metrolla/recording-state/a/west.json", "/run/metrolla/west.json", "/tmp/west.json",
    "/run/metrolla/recording-state/.hidden.json", "/run/metrolla/recording-state/a b.json",
    "/run/metrolla/recording-state/" + "a" * 130 + ".json",
])
def test_state_file_path_rules(recordings, value):
    put(recordings, GOOD)
    with pytest.raises(s.Refused) as e:
        s.parse(dict(REC, RECORDING_STATE_FILE=value))
    assert any(p.startswith("RECORDING_STATE_FILE=") and "is not a state file path" in p for p in e.value.problems)


def test_state_file_names_at_the_limit_are_accepted(recordings):
    put(recordings, GOOD)
    for name in ("a" * 123 + ".json", "dock_west.2.json", "x-y.json", "9.json"):
        assert s.parse(dict(REC, RECORDING_STATE_FILE=STATE + name)).recording.state_file == STATE + name


def test_state_file_empty_refused(recordings):
    put(recordings, GOOD)
    with pytest.raises(s.Refused) as e:
        s.parse(dict(REC, RECORDING_STATE_FILE=""))
    assert any(p.startswith("RECORDING_STATE_FILE is set but empty") for p in e.value.problems)


def test_write_state_is_atomic(state_dir, monkeypatch):
    s.write_state(STATE + "west.json", {"state": "playing", "loops_done": 0, "started_at": "x"})
    assert json.loads((state_dir / "west.json").read_text())["state"] == "playing"
    assert oct((state_dir / "west.json").stat().st_mode & 0o777) == "0o644"
    # The new content goes to a temporary file in the same directory, then one rename.
    renames = []
    real = os.replace
    monkeypatch.setattr(s.os, "replace", lambda a, b: (renames.append((a, b)), real(a, b)))
    s.write_state(STATE + "west.json", {"state": "ended", "loops_done": 1})
    ((src, dst),) = renames
    assert os.path.dirname(src) == str(state_dir) and dst == str(state_dir / "west.json")
    assert json.loads((state_dir / "west.json").read_text()) == {"state": "ended", "loops_done": 1}
    assert sorted(p.name for p in state_dir.iterdir()) == ["west.json"]


def test_write_state_failure_leaves_the_old_file_and_no_temporary(state_dir, monkeypatch):
    s.write_state(STATE + "west.json", {"state": "playing"})

    def boom(a, b):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(s.os, "replace", boom)
    with pytest.raises(OSError):
        s.write_state(STATE + "west.json", {"state": "ended"})
    assert json.loads((state_dir / "west.json").read_text()) == {"state": "playing"}
    assert sorted(p.name for p in state_dir.iterdir()) == ["west.json"]


def test_run_writes_the_first_state_and_tells_the_driver(recordings, state_dir, monkeypatch, tmp_path):
    put(recordings, GOOD)
    calls = []
    monkeypatch.setattr(s.os, "execve", lambda path, argv, envp: calls.append((argv, envp)))
    monkeypatch.setattr(s.time, "time", lambda: 1796425805.7)
    s.main(["run"], dict(REC, RECORDING_STATE_FILE=STATE + "west.json", SEYOND_RUN_DIR=str(tmp_path / "run"),
                         ROS_HOME=str(tmp_path)))
    ((argv, envp),) = calls
    doc = json.loads((state_dir / "west.json").read_text())
    assert doc == {"state": "playing", "loops_done": 0, "started_at": "2026-12-04T23:10:05Z"}
    assert envp[s.STARTED_AT_ENV] == "2026-12-04T23:10:05Z"
    text = (tmp_path / "run" / "config.yaml").read_text()
    assert f'recording_state_file: "{STATE}west.json"' in text


def test_run_without_a_state_file_writes_none(recordings, state_dir, monkeypatch, tmp_path):
    put(recordings, GOOD)
    calls = []
    monkeypatch.setattr(s.os, "execve", lambda path, argv, envp: calls.append(envp))
    s.main(["run"], dict(REC, SEYOND_RUN_DIR=str(tmp_path / "run"), ROS_HOME=str(tmp_path)))
    (envp,) = calls
    assert s.STARTED_AT_ENV not in envp and list(state_dir.iterdir()) == []


def test_run_refuses_an_unwritable_state_directory(recordings, monkeypatch, tmp_path, capsys):
    put(recordings, GOOD)
    monkeypatch.setattr(s, "STATE_FS_ROOT", str(tmp_path / "absent") + "/")
    calls = []
    monkeypatch.setattr(s.os, "execve", lambda path, argv, envp: calls.append(argv))
    assert s.main(["run"], dict(REC, RECORDING_STATE_FILE=STATE + "west.json",
                                SEYOND_RUN_DIR=str(tmp_path / "run"))) == 1
    assert calls == []
    (line,) = capsys.readouterr().err.splitlines()
    assert "RECORDING_STATE_FILE='/run/metrolla/recording-state/west.json' cannot be written" in line
    assert "a writable directory mounted at /run/metrolla/recording-state/" in line


def test_check_writes_no_state(recordings, state_dir, capsys):
    put(recordings, GOOD)
    assert s.main(["check", "--json"], dict(REC, RECORDING_STATE_FILE=STATE + "west.json")) == 0
    j = json.loads(capsys.readouterr().out)
    assert j["recording"]["state_file"] == STATE + "west.json"
    assert j["sources"]["RECORDING_STATE_FILE"] == "env"
    assert list(state_dir.iterdir()) == []


@pytest.mark.parametrize("name,hint", [("RECORDING_STATE", "RECORDING_STATE_FILE"),
                                       ("RECORDING_STATEFILE", "RECORDING_STATE_FILE")])
def test_state_file_typos(recordings, name, hint):
    put(recordings, GOOD)
    with pytest.raises(s.Refused) as e:
        s.parse(dict(REC, **{name: STATE + "west.json"}))
    assert any(p.startswith(f"{name} is not a variable this image knows (did you mean {hint}?)")
               for p in e.value.problems)
