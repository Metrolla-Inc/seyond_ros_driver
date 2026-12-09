"""Unit tier: the sensor's angle table (RECORDING_METADATA in the contract, hv_table_file in the
render, sensor-tool get-hv-table to save it) and the start-up scan's typing of the data packets
(xyz, sphere, compact sphere). Every pcap and table is built here or by docker/smoke/fake_seyond.py;
no real recording is used (the rules were checked by hand against a real Robin-W's capture and
table, which are not in the repository).
"""

from __future__ import annotations

import inspect
import io
import json
import os
import struct
import sys
from pathlib import Path

import pytest
import yaml

import sensor_tool
import seyond_env as s
from fake_seyond_sensor import FakeSeyond

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "docker" / "smoke"))
import fake_seyond as f  # noqa: E402

DIR = s.RECORDINGS_DIR
REC = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w",
       "RECORDING_FILE": DIR + "a.pcap", "RECORDING_FORMAT": "pcap"}
TABLE = f.hv_table()
A = "127.0.61.1"


@pytest.fixture(autouse=True)
def recordings(tmp_path, monkeypatch):
    root = tmp_path / "recordings"
    root.mkdir()
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(root) + "/")
    return root


def put(root: Path, data: bytes, name: str) -> str:
    (root / name).write_bytes(data)
    return DIR + name


def compact(frames: int = 2) -> bytes:
    return f.pcap_file(list(f.frames(frames, 2, 16, "compact")), 8010)


def xyz(frames: int = 2) -> bytes:
    return f.pcap_file(list(f.frames(frames, 2, 4)), 8010)


def typed(kind: int, count: int = 3, port: int = 8010) -> bytes:
    """count packets of InnoItemType `kind` (only the header matters to the scan)."""
    pkts = [f.packet(0, n, kind, [b"\0" * 8], 8, f.START_US, 0) for n in range(count)]
    return f.pcap_file(pkts, port)


def with_table(table: bytes = TABLE, data: bytes | None = None, root: Path | None = None) -> dict:
    put(root, compact() if data is None else data, "a.pcap")
    return dict(REC, RECORDING_METADATA=put(root, table, "a.hvtable"))


def refused(env) -> list[str]:
    with pytest.raises(s.Refused) as exc:
        s.parse(env)
    return exc.value.problems


def table_of(kind: int, payload: int, crc: bool = True, size: int | None = None) -> bytes:
    """A table packet of type `kind` with a zero payload of `payload` bytes."""
    data = f.packet(0, 0, kind, [b"\0" * payload], min(payload, 65535), 0.0, 0, major=0, minor=0,
                    lidar_type=0, lidar_mode=0)
    if size is not None:
        data = data[:10] + struct.pack("<I", size) + data[14:]
    if not crc:
        data = data[:6] + struct.pack("<I", struct.unpack_from("<I", data, 6)[0] ^ 1) + data[10:]
    return data


# ---------------------------------------------------------------- the table's rules


def test_the_synthetic_table_is_a_robin_w_table():
    problem, facts = s.check_hv_table(TABLE)
    assert problem is None
    assert (facts["bytes"], facts["type"], facts["model"], facts["version"]) == (50512, 100, "Robin-W", "0.1")
    assert len(facts["sha256"]) == 64
    # The header as a real Robin-W's reply (2 Dec 2026): magic, packet version 0.0, size, type 100,
    # one item of 50,442 bytes, flags 0x880; payload version 0.1, id 0.
    assert struct.unpack_from("<HBB", TABLE, 0) == (0x176A, 0, 0)
    assert struct.unpack_from("<I", TABLE, 10)[0] == len(TABLE) == 70 + s.HV_TABLE_TYPES[100][1]
    assert struct.unpack_from("<I", TABLE, 38)[0] == 100 | (1 << 8)
    assert struct.unpack_from("<HIH", TABLE, 42) == (50442, 0, 0x880)
    assert TABLE[70:80] == bytes([0, 1]) + bytes(8)


@pytest.mark.parametrize("data,needle", [
    (b"", "is 0 bytes, shorter than the 70-byte header"),
    (TABLE[:69], "is 69 bytes, shorter than the 70-byte header"),
    (b"\xd4\xc3\xb2\xa1" + TABLE[4:], "it starts d4 c3, not the SDK's packet magic 6a 17"),
    (TABLE[:38] + bytes([13]) + TABLE[39:], "is a packet of type 13, not an angle table"),
    (TABLE[:-1], "says it is 50512 bytes long and is 50511 bytes"),
    (TABLE + b"\0", "says it is 50512 bytes long and is 50513 bytes"),
    (table_of(100, 50441), "is 50511 bytes; a Robin-W angle table (type 100) is at least 50512"),
    (table_of(105, 1000), "a Robin-E2 angle table (type 105) is at least 399952"),
    (table_of(100, 50442, crc=False), "fails its checksum"),
    (TABLE[:5000] + bytes([TABLE[5000] ^ 0xFF]) + TABLE[5001:], "fails its checksum"),
])
def test_what_is_not_a_table(data, needle):
    problem, _ = s.check_hv_table(data)
    assert problem is not None and needle in problem, problem


def test_too_big_is_refused():
    data = table_of(100, s.HV_TABLE_MAX)
    problem, _ = s.check_hv_table(data)
    assert f"at most {s.HV_TABLE_MAX} bytes" in problem


@pytest.mark.parametrize("kind", sorted(s.HV_TABLE_TYPES))
def test_every_table_type_of_its_size_passes(kind):
    problem, facts = s.check_hv_table(table_of(kind, s.HV_TABLE_TYPES[kind][1]))
    assert problem is None and facts["model"] == s.HV_TABLE_TYPES[kind][0]


def test_sensor_tool_checks_with_the_same_function():
    """The image checks RECORDING_METADATA with the code sensor-tool saved it with."""
    assert inspect.getsource(s.check_hv_table) == inspect.getsource(sensor_tool.check_hv_table)
    for name in ("HV_TABLE_HEADER", "HV_TABLE_MAX", "HV_TABLE_TYPES"):
        assert getattr(s, name) == getattr(sensor_tool, name), name
    for data in (TABLE, TABLE[:-1], table_of(100, 50442, crc=False), b"x" * 80):
        assert s.check_hv_table(data) == sensor_tool.check_hv_table(data)


# ---------------------------------------------------------------- the scan's typing of the data


@pytest.mark.parametrize("data,kind,types", [
    (xyz(), "xyz", {"8": 4}),
    (typed(7), "sphere", {"7": 3}),
    (typed(1), "sphere", {"1": 3}),
    (compact(), "compact sphere", {"13": 4}),
    (typed(16), "compact sphere", {"16": 3}),
    (typed(3), None, {"3": 3}),  # message packets only: no point-cloud packet
    (f.pcap_file([f.packet(0, 0, 13, [b"\0" * 8], 8, f.START_US, 0)], 8011)
     + f.pcap_file(list(f.frames(1, 2, 4)), 8010)[24:], "xyz", {"8": 2}),  # other ports do not count
])
def test_data_type_of_the_packets_to_data_port(recordings, data, kind, types):
    problems, facts = s.inspect_recording(put(recordings, data, "a.pcap"), 8010)
    assert problems == [] and facts["data_type"] == kind and facts["packet_types"] == types


def test_compact_wins_over_the_other_kinds(recordings):
    data = f.pcap_file([f.packet(0, n, k, [b"\0" * 8], 8, f.START_US, 0) for n, k in enumerate((8, 8, 13))], 8010)
    assert s.inspect_recording(put(recordings, data, "a.pcap"), 8010)[1]["data_type"] == "compact sphere"


def test_a_later_fragment_and_a_short_payload_are_not_typed(recordings):
    import test_recording as r
    short = r.eth(r.udp_ip(8010, b"\x6a\x17" + bytes(30)))
    later = r.eth(r.udp_ip(8010, b"\x6a\x17" + bytes(60), frag=0x0010))
    _, facts = s.inspect_recording(put(recordings, r.pcap([short, later]), "a.pcap"), 8010)
    assert facts["packet_types"] == {} and facts["data_type"] is None


# ---------------------------------------------------------------- the contract


def test_xyz_and_sphere_recordings_need_no_table(recordings):
    for data in (xyz(), typed(7)):
        put(recordings, data, "a.pcap")
        st = s.parse(REC)
        assert st.recording.hv_table is None
        assert yaml.safe_load(s.render(st))["lidars"][0]["lidar"]["hv_table_file"] == ""


def test_compact_without_a_table_is_refused(recordings):
    put(recordings, compact(), "a.pcap")
    assert refused(REC) == [
        f"RECORDING_FILE='{DIR}a.pcap' is compact (sphere) data (4 Robin-W compact packets, type 13), which needs "
        "the sensor's angle table: RECORDING_METADATA=<file saved with sensor-tool get-hv-table> (under "
        f"{DIR}, from the sensor that made the recording)"]


def test_compact_with_its_table_renders_hv_table_file(recordings, capsys):
    env = with_table(root=recordings)
    st = s.parse(env)
    lidar = yaml.safe_load(s.render(st))["lidars"][0]["lidar"]
    assert lidar["hv_table_file"] == DIR + "a.hvtable" and lidar["pcap_file"] == DIR + "a.pcap"
    assert "# RECORDING_METADATA /var/lib/metrolla/recordings/a.hvtable: the sensor's angle table (Robin-W, type 100)" in s.render(st)
    assert s.main(["check", "--json"], env) == 0
    rec = json.loads(capsys.readouterr().out)["recording"]
    assert rec["data_type"] == "compact sphere" and rec["packet_types"] == {"13": 4}
    assert rec["hv_table"] == {"file": DIR + "a.hvtable", "bytes": 50512, "type": 100, "version": "0.1",
                               "model": "Robin-W", "sha256": s.check_hv_table(TABLE)[1]["sha256"]}


def test_a_table_with_an_xyz_recording_is_accepted_and_rendered(recordings):
    lidar = yaml.safe_load(s.render(s.parse(with_table(data=xyz(), root=recordings))))["lidars"][0]["lidar"]
    assert lidar["hv_table_file"] == DIR + "a.hvtable"


def test_a_table_of_another_model_is_refused(recordings):
    env = with_table(table_of(101, s.HV_TABLE_TYPES[101][1]), root=recordings)
    assert refused(env) == [
        f"RECORDING_METADATA='{DIR}a.hvtable' is a Robin-ELITE angle table (type 101), and RECORDING_FILE holds "
        "Robin-W compact data (type 13), which needs a Robin-W table (type 100); accepted: the table of the sensor "
        "that made the recording"]


@pytest.mark.parametrize("data,needle", [
    (TABLE[:-10], "says it is 50512 bytes long and is 50502 bytes"),
    (xyz(), "is not an angle table: it starts d4 c3"),
    (b"", "is 0 bytes"),
])
def test_a_file_that_is_no_table_is_refused_naming_recording_metadata(recordings, data, needle):
    problems = refused(with_table(data, root=recordings))
    assert len(problems) == 1, problems  # the compact data's own refusal is not added
    assert problems[0].startswith(f"RECORDING_METADATA='{DIR}a.hvtable' ") and needle in problems[0]
    assert problems[0].endswith("accepted: the file sensor-tool get-hv-table saves from the sensor that made the recording")


@pytest.mark.parametrize("path", [
    "a.hvtable", "/tmp/a.hvtable", DIR, DIR + "../a.hvtable", DIR + "./a.hvtable", DIR + "a b.hvtable",
    "/var/lib/metrolla/recordingsx/a.hvtable",
])
def test_bad_metadata_paths(recordings, path):
    put(recordings, compact(), "a.pcap")
    problems = refused(dict(REC, RECORDING_METADATA=path))
    assert any(p.startswith(f"RECORDING_METADATA={s.shown(path)} is not a recording path") for p in problems), problems


def test_metadata_path_too_long(recordings):
    put(recordings, compact(), "a.pcap")
    path = DIR + "a" * (s.MAX_RECORDING_PATH - len(DIR) + 1)
    assert any(p.startswith("RECORDING_METADATA=") and "characters long" in p for p in refused(dict(REC, RECORDING_METADATA=path)))


def test_metadata_missing_directory_unreadable_and_link_out(recordings, tmp_path):
    put(recordings, compact(), "a.pcap")
    assert any("RECORDING_METADATA='/var/lib/metrolla/recordings/none.hvtable' does not exist" in p
               for p in refused(dict(REC, RECORDING_METADATA=DIR + "none.hvtable")))
    (recordings / "d").mkdir()
    assert any(p.startswith(f"RECORDING_METADATA='{DIR}d' is not a regular file") for p in refused(dict(REC, RECORDING_METADATA=DIR + "d")))
    outside = tmp_path / "outside.hvtable"
    outside.write_bytes(TABLE)
    (recordings / "out.hvtable").symlink_to(outside)
    assert any("is a link out of" in p for p in refused(dict(REC, RECORDING_METADATA=DIR + "out.hvtable")))
    if os.getuid() != 0:
        path = put(recordings, TABLE, "locked.hvtable")
        (recordings / "locked.hvtable").chmod(0)
        assert any(p.startswith(f"RECORDING_METADATA='{path}' cannot be read") for p in refused(dict(REC, RECORDING_METADATA=path)))


def test_metadata_without_a_recording_is_refused():
    live = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10",
            "RECORDING_METADATA": DIR + "a.hvtable"}
    assert refused(live) == [f"RECORDING_METADATA='{DIR}a.hvtable' is set without RECORDING_FILE; accepted: unset, "
                             "or together with RECORDING_FILE"]


def test_empty_metadata_is_refused(recordings):
    put(recordings, xyz(), "a.pcap")
    assert any(p.startswith("RECORDING_METADATA is set but empty") for p in refused(dict(REC, RECORDING_METADATA="")))


def test_run_never_starts_compact_data_without_its_table(recordings, monkeypatch, tmp_path):
    put(recordings, compact(), "a.pcap")
    monkeypatch.setattr(s.os, "execve", lambda *a: pytest.fail("the driver must not start"))
    assert s.main(["run"], dict(REC, SEYOND_RUN_DIR=str(tmp_path / "run"))) == 1
    assert not (tmp_path / "run").exists()


def test_run_writes_hv_table_file(recordings, monkeypatch, tmp_path, capsys):
    env = dict(with_table(root=recordings), SEYOND_RUN_DIR=str(tmp_path / "run"), ROS_HOME=str(tmp_path / "ros"))
    monkeypatch.setattr(s.os, "execve", lambda *a: None)
    s.main(["run"], env)
    assert f'      hv_table_file: "{DIR}a.hvtable"\n' in (tmp_path / "run" / "config.yaml").read_text()


# ---------------------------------------------------------------- sensor-tool get-hv-table


@pytest.fixture
def tool(monkeypatch):
    monkeypatch.setattr(sensor_tool, "PORTS", dict(sensor_tool.PORTS))

    def run(fake, *argv):
        sensor_tool.PORTS.update(command=fake.command_port, http=fake.http_port)
        printed = io.StringIO()
        status = sensor_tool.main(["get-hv-table", *[str(a) for a in argv]], stdout=printed)
        lines = printed.getvalue().splitlines()
        assert len(lines) == 1
        answer = json.loads(lines[0])
        assert set(answer) == {"sensor_tool", "vendor", "command", "ip", "ok", "outcome", "exit_code", "message", "out",
                               "bytes", "sha256", "model", "fw", "table", "sessions", "warnings"}
        assert (answer["sensor_tool"], answer["vendor"], answer["command"]) == (1, "seyond", "get-hv-table")
        assert answer["exit_code"] == status == sensor_tool.EXIT[answer["outcome"]]
        assert answer["ok"] is (answer["outcome"] == "reported")
        assert answer["sessions"]["command"] == 0 and fake.connections == 0  # HTTP only, never TCP 8002
        return answer, status
    return run


def test_get_hv_table_saves_the_sensors_table(tool, tmp_path):
    out = tmp_path / "dock_west.hvtable"
    with FakeSeyond(A, table=TABLE) as fake:
        answer, status = tool(fake, "--ip", A, "--out", out, "--model", "robin-w", "--timeout", "1")
    assert status == 0 and answer["outcome"] == "reported" and answer["ok"] is True
    assert out.read_bytes() == TABLE and out.stat().st_mode & 0o777 == 0o644
    assert (answer["bytes"], answer["sha256"], answer["model"], answer["fw"]) == (
        50512, s.check_hv_table(TABLE)[1]["sha256"], "w", "fake-fw-1.2.3")
    assert answer["table"] == {"type": 100, "model": "Robin-W", "version": "0.1"} and answer["warnings"] == []
    assert fake.requests == ["/command/?get_sn", "/command/?get_model", "/command/?get_fw_version",
                             "/command/?get_anglehv_table"]
    assert answer["sessions"] == {"command": 0, "http": 5, "max_concurrent": 0}  # incl. the get-lidar-info try (no REST port here)
    assert sorted(p.name for p in tmp_path.iterdir()) == ["dock_west.hvtable", "recordings"]  # no temporary file left


def test_get_hv_table_needs_no_stopped_driver_and_replaces_atomically(tool, tmp_path):
    out = tmp_path / "t.hvtable"
    out.write_bytes(b"old")
    out.chmod(0o600)
    with FakeSeyond(A, table=TABLE) as fake:
        answer, status = tool(fake, "--ip", A, "--out", out)
    assert status == 0 and out.read_bytes() == TABLE and out.stat().st_mode & 0o777 == 0o644


def test_no_table_from_the_sensor_is_no_answer_and_writes_nothing(tool, tmp_path):
    out = tmp_path / "t.hvtable"
    with FakeSeyond(A, table=None) as fake:
        answer, status = tool(fake, "--ip", A, "--out", out)
    assert (status, answer["outcome"]) == (1, "no-answer") and "get_anglehv_table" in answer["message"]
    assert not out.exists()


@pytest.mark.parametrize("bad", [TABLE[:-1], table_of(100, 50442, crc=False), b"<html>not found</html>"])
def test_a_reply_that_is_no_table_fails_and_keeps_the_old_file(tool, tmp_path, bad):
    out = tmp_path / "t.hvtable"
    out.write_bytes(b"old")
    with FakeSeyond(A, table=bad) as fake:
        answer, status = tool(fake, "--ip", A, "--out", out)
    assert (status, answer["outcome"]) == (1, "failed") and answer["message"].startswith("the sensor's reply ")
    assert answer["message"].endswith("nothing was written") and out.read_bytes() == b"old"
    assert sorted(p.name for p in tmp_path.iterdir()) == ["recordings", "t.hvtable"]


def test_a_table_of_another_model_than_the_sensor_says_is_saved_with_a_warning(tool, tmp_path):
    with FakeSeyond(A, model="l", table=TABLE) as fake:
        answer, status = tool(fake, "--ip", A, "--out", tmp_path / "t.hvtable")
    assert status == 0 and answer["warnings"] == ["the sensor says model 'l', whose table is type 101, and sent type 100"]


def test_nothing_there(tool, tmp_path):
    answer, status = tool(FakeSeyond(A), "--ip", A, "--out", tmp_path / "t.hvtable", "--timeout", "0.5")
    assert (status, answer["outcome"]) == (1, "no-answer") and not (tmp_path / "t.hvtable").exists()


@pytest.mark.parametrize("argv,needle", [
    (["--ip", A], "usage:"),
    (["--out", "x"], "usage:"),
    (["--ip", "not-an-ip", "--out", "x"], "usage:"),
    (["--ip", A, "--out", "/nonexistent-dir/t.hvtable"], "does not exist; nothing was asked"),
])
def test_arguments_are_checked_before_anything_is_asked(tool, argv, needle):
    with FakeSeyond(A, table=TABLE) as fake:
        answer, status = tool(fake, *argv)
        assert fake.requests == []
    assert (status, answer["outcome"]) == (1, "refused") and needle in answer["message"]


def test_out_is_a_directory(tool, tmp_path):
    with FakeSeyond(A, table=TABLE) as fake:
        answer, status = tool(fake, "--ip", A, "--out", tmp_path)
        assert fake.requests == []
    assert (status, answer["outcome"]) == (1, "refused") and "is a directory" in answer["message"]


def test_the_reader_asks_for_nothing_else():
    """The table is the reader's only binary read; the port is the HTTP one (8010), never 80 or 8088."""
    assert sensor_tool.HTTP_TABLE == "anglehv_table" and sensor_tool.PORTS["http"] == 8010
    reader = sensor_tool.Reader(None)
    with pytest.raises(RuntimeError):
        reader._get("127.0.0.1", "set_anglehv_table", 1, 10)
    with pytest.raises(RuntimeError):
        reader.http("127.0.0.1", "anglehv_table")  # not as text
    text = (REPO / "docker" / "sensor_tool.py").read_text()
    assert ":8088" not in text.replace("`:8088/reboot?safe_code=1`", "")
