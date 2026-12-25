"""sensor-tool (docker/sensor_tool.py) against a fake Seyond on loopback (fake_seyond_sensor.py): the
rules of interface version 1, each with its test, every outcome of every command, and the answer's
shape as metrolla-hostd checks it. No real sensor is contacted: only 127.0.0.0/8, and one refusal
that sends nothing."""

from __future__ import annotations

import hashlib
import inspect
import io
import json
import subprocess
import sys
import threading
from pathlib import Path

import pytest

import sensor_tool
from fake_seyond_sensor import FakeSeyond, free_ports

REPO = Path(__file__).resolve().parents[2]
TOOL = REPO / "docker" / "sensor_tool.py"
SDK = REPO / "src" / "seyond_lidar_ros" / "src" / "seyond_sdk"
A, B = "127.0.61.1", "127.0.61.2"
MASK = "255.0.0.0"
KEYS = {"sensor_tool", "vendor", "command", "ip", "outcome", "exit_code", "message", "identity", "before", "wanted", "after",
        "changed", "unsupported", "reboot", "verified", "answers_at", "sessions", "warnings"}
NET = ["--new-ip", B, "--netmask", MASK, "--gateway", "0.0.0.0"]
DEST = ["--dest-ip", "127.0.0.1", "--data-port", "8010"]
PTP = ["--transport", "UDPv4", "--domain", "0", "--delay-mechanism", "E2E", "--timescale", "TAI", "--profile", "1588v2", "--clock-source", "ptp"]
NTP = ["--source", "ntp", "--ntp-server", "127.0.0.1"]
SETS = {"set-net": NET, "set-dest": DEST, "set-ptp": PTP, "set-time": NTP}
NUMBERS = "set_network 127 0 61 2 255 0 0 0 0 0 0 0"

# What metrolla-hostd accepts from a tool: metrolla-edge src/metrolla_edge/sensor_program.py,
# TOOL_OUTCOMES and check_answer (branch feat/sensor-program), written out here.
HOSTD_OUTCOMES = {"reported": 0, "set": 0, "unchanged": 0, "changes": 2, "refused": 1, "failed": 1, "no-answer": 1, "unsupported": 3, "unverified": 5}


def hostd_check(status: int, output: str, vendor: str, command: str) -> dict:
    assert len(output) <= 64 * 1024
    lines = [line for line in output.splitlines() if line.strip()]
    assert len(lines) == 1, "one JSON object, on one line"
    answer = json.loads(lines[0])
    assert isinstance(answer, dict) and answer.get("sensor_tool") == 1
    outcome = answer.get("outcome")
    assert isinstance(outcome, str) and outcome in HOSTD_OUTCOMES and HOSTD_OUTCOMES[outcome] == status and answer.get("exit_code") == status
    assert answer.get("vendor") == vendor and answer.get("command") == command
    assert isinstance(answer["message"], str) and answer["message"]
    for key in ("before", "wanted", "after", "identity"):
        assert answer[key] is None or isinstance(answer[key], dict)
    for key in ("before", "after"):  # hostd reads net, dest, ptp and channel of a state
        assert answer[key] is None or {"net", "dest", "ptp", "channel"} <= set(answer[key])
    if answer["identity"] is not None:
        assert set(answer["identity"]) == {"vendor", "model", "serial", "mac", "firmware"}
    assert all(isinstance(c, str) for c in answer["changed"]) and all(isinstance(w, str) for w in answer["warnings"])
    assert all(set(u) == {"setting", "reason"} for u in answer["unsupported"])
    assert answer["reboot"] in ("none", "sent", "needed") and answer["verified"] in (None, True, False)
    return answer


@pytest.fixture(autouse=True)
def quick(monkeypatch):
    monkeypatch.setattr(sensor_tool, "PAUSE", 0.05)
    monkeypatch.setattr(sensor_tool, "POLL_TIMEOUT", 0.5)
    monkeypatch.setattr(sensor_tool, "SETTLE", 0.3)
    monkeypatch.setattr(sensor_tool, "RESTART", 0.0)
    monkeypatch.setattr(sensor_tool, "ALLOW_LOOPBACK", True)
    monkeypatch.setattr(sensor_tool, "PORTS", dict(sensor_tool.PORTS))


def run(fake, *argv, expect=None, stopped=True, verify="3"):
    """One tool run against `fake`: (answer, exit status). The answer is checked as hostd checks it."""
    sensor_tool.PORTS.update(command=fake.command_port, http=fake.http_port, rest=free_ports()[0])  # no REST port: like a Robin-W
    words = [str(word) for word in argv] + ["--model", "robin-w", "--timeout", "1"]
    if argv[0] in SETS:
        words += ["--verify-timeout", verify]
    printed = io.StringIO()
    status = sensor_tool.main(words + (["--driver-stopped"] if stopped else []), stdout=printed)
    answer = hostd_check(status, printed.getvalue(), "seyond", argv[0])
    assert set(answer) == KEYS
    assert answer["sessions"]["max_concurrent"] <= 1 and set(answer["sessions"]) == {"command", "http", "max_concurrent"}
    assert fake.max_open <= 1
    if expect is not None:
        assert answer["outcome"] == expect, answer
    return answer, status


# --- reading ----------------------------------------------------------------------------------------


def test_probe_is_http_alone_and_needs_no_stopped_driver():
    with FakeSeyond(A) as fake:
        answer, status = run(fake, "probe", "--ip", A, expect="reported", stopped=False)
        assert status == 0
        assert answer["identity"] == {"vendor": "seyond", "model": "w", "serial": "SEY-FAKE-0001", "mac": None, "firmware": "fake-fw-1.2.3"}
        assert answer["sessions"] == {"command": 0, "http": 4, "max_concurrent": 0}  # the 4th: get-lidar-info, no answer
        assert fake.received == [] and fake.connections == 0
        assert fake.requests == ["/command/?get_sn", "/command/?get_model", "/command/?get_fw_version"]


def test_get_net_reports_what_the_sensor_says():
    with FakeSeyond(A, gateway="127.0.0.254", time_config=1, automotive=0, stamping=0) as fake:
        answer, status = run(fake, "get-net", "--ip", A, expect="reported")
        assert status == 0
        assert answer["after"] == {
            "net": {"ip": A, "netmask": MASK, "gateway": "127.0.0.254"},
            "dest": {"ip": "127.0.0.1", "data_port": 8010, "persistent": False, "message_port": 8010, "status_port": 8010},
            "ptp": {"clock_source": "ptp", "profile": "1588v2", "transport": "UDPv4", "domain": None, "status": None,
                    "ptp_automotive": 0, "time_stamping": 0, "ptp_en": None, "ntp_en": None, "gps_pps_en": None,
                    "delay_mechanism": "E2E", "time_source": "ptp"},
            "time": {"source": None, "ntp_server": None, "ptp_en": None, "ntp_en": None, "gps_pps_en": None, "sync": None},
            "channel": "tcp8002+http"}
        assert answer["identity"]["serial"] == "SEY-FAKE-0001" and answer["warnings"] == []
        assert fake.received == ["get_network", "get_i_config time", "get_status"]
        assert answer["sessions"] == {"command": 3, "http": 6, "max_concurrent": 1}  # incl. get-lidar-info (no REST port here)


def test_a_sensor_on_gptp_and_its_own_clock_is_reported_so():
    with FakeSeyond(A, udp="0,0,0,0") as fake:  # automotive 1, time_config 0 (host), no stream asked for
        answer, _ = run(fake, "get-net", "--ip", A, expect="reported")
        ptp = answer["after"]["ptp"]
        assert (ptp["profile"], ptp["transport"], ptp["delay_mechanism"], ptp["ptp_automotive"]) == ("gPTP", "L2", "P2P", 1)
        assert ptp["time_source"] == "host" and ptp["clock_source"] is None  # no setting chooses it: null unless it says PTP
        assert answer["after"]["net"]["gateway"] is None
        assert answer["after"]["dest"] == {"ip": None, "data_port": None, "persistent": False, "message_port": None, "status_port": None}


@pytest.mark.parametrize("form, expected", [
    ("labelled", (A, MASK, "127.0.0.254")),
    ("labelled-other", (A, MASK, "127.0.0.254")),
    ("plain", (A, MASK, "127.0.0.254")),
    ("plain-two", (A, MASK, None)),
    ("garbage", (A, None, None)),  # not understood: the address is where it answers, the rest is not known
    ("invalid", (A, None, None)),
])
def test_the_get_network_reply_is_read_leniently_and_never_guessed(form, expected):
    with FakeSeyond(A, gateway="127.0.0.254", network_reply=form) as fake:
        answer, _ = run(fake, "get-net", "--ip", A, expect="reported")
        net = answer["after"]["net"]
        assert (net["ip"], net["netmask"], net["gateway"]) == expected
        assert any("get_network was not understood" in w for w in answer["warnings"]) == (expected[1] is None)


@pytest.mark.parametrize("reply, expected", [
    ("ip=10.1.2.3\nnetmask=255.255.255.0\ngateway=0.0.0.0", {"ip": "10.1.2.3", "netmask": "255.255.255.0", "gateway": None}),
    ("gateway: 10.1.2.1; mask: 255.255.0.0; addr: 10.1.2.3", {"ip": "10.1.2.3", "netmask": "255.255.0.0", "gateway": "10.1.2.1"}),
    ("10.1.2.3 255.255.255.0 10.1.2.1", {"ip": "10.1.2.3", "netmask": "255.255.255.0", "gateway": "10.1.2.1"}),
    ("10.1.2.3 10.1.2.1 255.255.255.0", None),  # the second address is no netmask: the order is not the one known
    ("10.1.2.3", None),
    ("1.2.3.4 255.255.255.0 1.2.3.1 9.9.9.9", None),
    ("ip=999.1.2.3 netmask=255.255.255.0", None),
    ("", None),
])
def test_parse_network(reply, expected):
    assert sensor_tool.parse_network(reply) == expected


def test_nothing_there_is_no_answer():
    fake = FakeSeyond(A)  # never started: nothing listens
    for command in ("probe", "get-net"):
        answer, status = run(fake, command, "--ip", A, expect="no-answer")
        assert status == 1 and "no Seyond answers" in answer["message"]
    answer, status = run(fake, "set-net", "--ip", A, *NET, expect="no-answer")
    assert status == 1 and answer["sessions"]["command"] == 0


def test_something_that_is_not_a_seyond_is_no_answer():
    with FakeSeyond(A, serial="") as fake:
        run(fake, "probe", "--ip", A, expect="no-answer")
        assert fake.received == []


# --- the rules ---------------------------------------------------------------------------------------


def test_every_write_needs_driver_stopped_and_sends_nothing_without_it():
    with FakeSeyond(A) as fake:
        for command, words in SETS.items():
            answer, status = run(fake, command, "--ip", A, *words, expect="refused", stopped=False)
            assert status == 1 and "--driver-stopped" in answer["message"]
            assert answer["sessions"] == {"command": 0, "http": 0, "max_concurrent": 0}
        assert fake.received == [] and fake.requests == [] and fake.connections == 0


def test_a_read_over_the_command_port_needs_driver_stopped_too():
    """TCP 8002 is the control session: get-net and the dry runs that read it are refused beside a
    running driver, before any connection."""
    with FakeSeyond(A) as fake:
        for argv in (["get-net", "--ip", A], ["set-net", "--ip", A, *NET, "--dry-run"], ["set-ptp", "--ip", A, *PTP, "--dry-run"]):
            answer, _ = run(fake, *argv, expect="refused", stopped=False)
            assert "--driver-stopped" in answer["message"] and answer["sessions"]["command"] == 0
        assert fake.received == [] and fake.connections == 0 and fake.requests == []


def test_the_reader_itself_refuses_the_command_port_beside_a_running_driver():
    with FakeSeyond(A) as fake:
        sensor_tool.PORTS.update(command=fake.command_port, http=fake.http_port)
        args = sensor_tool.parse_arguments(["get-net", "--ip", A])  # no --driver-stopped
        reader = sensor_tool.Reader(sensor_tool.Run(args, sensor_tool.blank("seyond"), sensor_tool.Sessions(("command",), ("http",))))
        for text in sensor_tool.READ_COMMANDS:
            with pytest.raises(sensor_tool.Stop) as stop:
                reader.command(A, text)
            assert stop.value.outcome == "refused" and "--driver-stopped" in stop.value.message
        assert fake.received == [] and fake.connections == 0


def test_reads_and_dry_runs_send_no_write():
    with FakeSeyond(A) as fake:
        run(fake, "probe", "--ip", A, expect="reported")
        run(fake, "get-net", "--ip", A, expect="reported")
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--dry-run", expect="changes")
        assert status == 2 and answer["changed"] == ["net.ip"]
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, "--dry-run", expect="changes")
        assert status == 2 and answer["changed"] == ["ptp.ptp_automotive", "ptp.time_stamping"]
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="unsupported")  # this fake has no PCS_ENV
        assert status == 3
        assert fake.writes() == [] and set(fake.received) <= {*sensor_tool.READ_COMMANDS, sensor_tool.FILE_READ}
        assert fake.received and all(path.startswith("/command/?get_") for path in fake.requests)
        assert fake.stored == fake.live == {"ip": A, "netmask": MASK, "gateway": "0.0.0.0"} and fake.time == {"ptp_automotive": 1, "time_stamping": 1}


def test_the_reading_code_cannot_send_a_write(monkeypatch):
    with FakeSeyond(A) as fake:
        sensor_tool.PORTS.update(command=fake.command_port, http=fake.http_port)
        args = sensor_tool.parse_arguments(["get-net", "--ip", A, "--driver-stopped"])
        reader = sensor_tool.Reader(sensor_tool.Run(args, sensor_tool.blank("seyond"), sensor_tool.Sessions(("command",), ("http",))))
        for text in (NUMBERS, f"set_network {B} {MASK} 0", "set_i_config time ptp_automotive 0", "reboot 1", "get_network\nreboot 1", ""):
            with pytest.raises(RuntimeError, match="the reader does not send"):
                reader.command(A, text)
        for name in ("reboot", "udp_ports_ip=1,1,1", "mode"):
            with pytest.raises(RuntimeError, match="the reader does not ask"):
                reader.http(A, name)
        assert fake.received == [] and fake.requests == [] and fake.connections == 0
        # The reader's own text has no write in it, and a run that reads never makes a Writer.
        source = inspect.getsource(sensor_tool.Reader)
        assert "set_" not in source and "reboot" not in source and "Writer" not in source

        def no_writer(*_args):
            raise AssertionError("a read made a Writer")
        monkeypatch.setattr(sensor_tool, "Writer", no_writer)
        run(fake, "probe", "--ip", A, expect="reported")
        run(fake, "get-net", "--ip", A, expect="reported")
        for command, words in SETS.items():
            run(fake, command, "--ip", A, *words, "--dry-run")
        assert fake.writes() == []


def test_a_writer_is_made_only_in_a_run_that_writes_with_the_driver_stopped():
    for argv in (["get-net", "--ip", A, "--driver-stopped"], ["set-net", "--ip", A, *NET, "--dry-run", "--driver-stopped"], ["set-net", "--ip", A, *NET]):
        args = sensor_tool.parse_arguments(argv)
        with pytest.raises(sensor_tool.Stop) as stop:
            sensor_tool.Writer(sensor_tool.Run(args, sensor_tool.blank("seyond"), sensor_tool.Sessions(("command",), ("http",))))
        assert stop.value.outcome == "refused"
    args = sensor_tool.parse_arguments(["set-ptp", "--ip", A, *PTP, "--driver-stopped"])
    writer = sensor_tool.Writer(sensor_tool.Run(args, sensor_tool.blank("seyond"), sensor_tool.Sessions(("command",), ("http",))))
    with pytest.raises(RuntimeError):  # the only [time] writes: the PTP-client and source keys to 0 or 1, and an NTP server address
        writer.set_time(A, "gps_baudrate", 9600)
    with pytest.raises(RuntimeError):
        writer.set_time(A, "time_stamping", 2)
    with pytest.raises(RuntimeError):
        writer.set_time(A, "ntp_server", "ntp.example.invalid")
    with pytest.raises(RuntimeError):
        writer.set_time(A, "ntp_server", '"10.0.0.1" reboot')


def test_never_two_control_connections_at_once():
    with FakeSeyond(A, apply="restart") as fake:  # the longest run: reads, a write, a restart, reads at both addresses
        answer, _ = run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert fake.connections == answer["sessions"]["command"] >= 5
        assert fake.max_open == 1 and answer["sessions"]["max_concurrent"] == 1
    sessions = sensor_tool.Sessions(("command",), ("http",))
    sessions.opening("command")
    sessions.opening("http")  # HTTP is not a control session
    with pytest.raises(RuntimeError, match="a second control connection"):
        sessions.opening("command")
    sessions.closed("command")
    sessions.opening("command")
    assert sessions.report() == {"command": 2, "http": 1, "max_concurrent": 1}  # the refused one was never opened


# --- set-dest ---------------------------------------------------------------------------------------


# The file of a Robin-W (Seyond, Robin W1G user manual V2.2, page 13), with documentation's group address.
ENV = (b"TCP_SERVICE_PORT=8010\nUDP_IP=239.0.0.91\nUDP_PORT_DATA=8100\nUDP_PORT_MESSAGE=8010\nUDP_PORT_STATUS=8010\n"
       b"#UDP_PORT_STATUS_LOCAL=8009\nSTATUS_INTERVAL_MS=50\nREFLECTANCE=2\nMULTIRETURN=1\n"
       b'LOG_OPTION="--log-filename /tmp/inno_pc_server.txt --log-file-rotate-number 3 --log-file-max-size-k 2000"\n'
       b"MIN_RUN_TIME=5\nMIN_RUN_TIME_SLEEP=5\n")
ENV_NOW = "8100,8010,8010,239.0.0.91"
ENV_NEW = (ENV.replace(b"UDP_IP=239.0.0.91", b"UDP_IP=127.0.0.1").replace(b"DATA=8100", b"DATA=8010"))
UPLOAD, REBOOT = "upload_internal_file PCS_ENV", "reboot 1"
WANTED = {"ip": "127.0.0.1", "data_port": 8010, "message_port": 8010, "status_port": 8010}


def with_env(**changes) -> FakeSeyond:
    return FakeSeyond(A, **{"env": ENV, "udp": ENV_NOW, **changes})


def said_what_it_had(answer: dict) -> bool:
    return any("UDP_IP=239.0.0.91; UDP_PORT_DATA=8100" in w for w in answer["warnings"])


def test_set_dest_changes_the_file_restarts_and_reads_back_and_is_idempotent():
    with with_env() as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, expect="set")
        assert status == 0 and answer["verified"] is True and answer["reboot"] == "sent" and answer["answers_at"] == A
        assert answer["changed"] == ["dest.ip", "dest.data_port"] and answer["wanted"] == {"dest": WANTED}
        assert fake.env == ENV_NEW and fake.uploads == [ENV_NEW] and fake.writes() == [UPLOAD, REBOOT] and fake.restarts == 1
        before, after = answer["before"]["dest"], answer["after"]["dest"]
        assert (before["ip"], before["data_port"], before["persistent"]) == ("239.0.0.91", 8100, True)
        assert {key: after[key] for key in WANTED} == WANTED
        # What the file had is kept in the answer, and in a warning, which the host's record has.
        assert before["file"] == {"ip": "239.0.0.91", "data_port": "8100", "message_port": "8010", "status_port": "8010",
                                  "lines": ["UDP_IP=239.0.0.91", "UDP_PORT_DATA=8100", "UDP_PORT_MESSAGE=8010", "UDP_PORT_STATUS=8010"],
                                  "bytes": len(ENV), "sha256": hashlib.sha256(ENV).hexdigest()}
        assert said_what_it_had(answer)
        assert fake.max_open == 1 and answer["sessions"]["max_concurrent"] == 1
        assert all(path.startswith("/command/?get_") for path in fake.requests)
        run(fake, "set-dest", "--ip", A, *DEST, expect="unchanged")
        assert fake.writes() == [UPLOAD, REBOOT]


def test_set_dest_puts_an_earlier_destination_back_as_the_host_does():
    """metrolla-hostd's revert is set-dest with the address and data port read before, a multicast one here."""
    even = ENV.replace(b"DATA=8100", b"DATA=8010")
    with with_env(env=even, udp="8010,8010,8010,239.0.0.91") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, "--dest-ip", "127.0.0.1", "--data-port", "9600", expect="set")
        assert answer["changed"] == ["dest.ip", "dest.data_port", "dest.message_port", "dest.status_port"]
        was = answer["before"]["dest"]
        run(fake, "set-dest", "--ip", A, "--dest-ip", was["ip"], "--data-port", was["data_port"], expect="set")
        assert fake.env == even and fake.udp == "8010,8010,8010,239.0.0.91" and fake.restarts == 2
    with with_env() as fake:  # message and status ports other than the data port do not come back: the call does not name them
        run(fake, "set-dest", "--ip", A, *DEST, expect="set")
        run(fake, "set-dest", "--ip", A, "--dest-ip", "239.0.0.91", "--data-port", "8100", expect="set")
        assert fake.udp == "8100,8100,8100,239.0.0.91"


def test_set_dest_writes_nothing_without_the_time_for_a_restart(monkeypatch):
    monkeypatch.setattr(sensor_tool, "RESTART", 80.0)
    with with_env() as fake:
        run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="changes")
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="refused", verify="60")
        assert "nothing was sent" in answer["message"] and fake.writes() == [] and answer["reboot"] == "none"
    with with_env(env=ENV_NEW, udp="8010,8010,8010,127.0.0.1") as fake:  # nothing to do needs no time
        run(fake, "set-dest", "--ip", A, *DEST, expect="unchanged", verify="1")


def test_set_dest_dry_run_reads_the_file_and_writes_nothing():
    with with_env() as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="changes")
        assert status == 2 and answer["changed"] == ["dest.ip", "dest.data_port"] and "restart it" in answer["message"]
        assert answer["before"]["dest"]["file"]["ip"] == "239.0.0.91" and answer["reboot"] == "none"
        assert fake.writes() == [] and fake.env == ENV


def test_set_dest_needs_the_stopped_driver_also_to_read():
    with with_env() as fake:
        for extra in ([], ["--dry-run"]):
            answer, _ = run(fake, "set-dest", "--ip", A, *DEST, *extra, expect="refused", stopped=False)
            assert "--driver-stopped" in answer["message"]
        assert fake.received == [] and fake.requests == []


def test_set_dest_refuses_an_address_no_sensor_can_send_to():
    with with_env() as fake:
        for address in ("0.0.0.0", "0.1.2.3", "255.255.255.255", "240.0.0.1", A):
            answer, _ = run(fake, "set-dest", "--ip", A, "--dest-ip", address, "--data-port", "8010", expect="refused")
            assert "nothing was sent" in answer["message"]
        assert fake.received == [] and fake.requests == []


def test_set_dest_on_a_sensor_without_the_file_is_unsupported():
    with FakeSeyond(A) as fake:  # it answers "Invalid command" to the download
        for extra in ([], ["--dry-run"]):
            answer, status = run(fake, "set-dest", "--ip", A, *DEST, *extra, expect="unsupported")
            assert status == 3 and [u["setting"] for u in answer["unsupported"]] == ["dest"] and answer["changed"] == []
            assert "Invalid command" in answer["unsupported"][0]["reason"]
        assert fake.writes() == []
    with with_env(env_fault="no-upload") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="unsupported")
        assert fake.writes() == [UPLOAD] and fake.env == ENV and answer["changed"] == [] and answer["reboot"] == "none"


def test_set_dest_with_nothing_there():
    answer, status = run(FakeSeyond(A), "set-dest", "--ip", A, *DEST, expect="no-answer")
    assert status == 1 and answer["reboot"] == "none"


def test_set_dest_restarts_only_when_the_file_already_says_so():
    with with_env(env=ENV_NEW) as fake:  # the file was written and the sensor not restarted since
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="changes")
        assert "already says so" in answer["message"]
        run(fake, "set-dest", "--ip", A, *DEST, expect="set")
        assert fake.writes() == [REBOOT] and fake.uploads == []
    with with_env(env=ENV_NEW, env_fault="boot-ignores") as fake:  # and nothing to put back when that does not help
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="failed")
        assert fake.writes() == [REBOOT] and "already had" in answer["message"] and answer["verified"] is False


@pytest.mark.parametrize("fault", ["ignored", "damaged"])
def test_a_file_the_sensor_did_not_keep_ends_without_a_restart(fault):
    with with_env(env_fault=fault) as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, expect="failed")
        assert status == 1 and "not restarted" in answer["message"] and answer["reboot"] == "none" and answer["verified"] is False
        assert fake.env == ENV and fake.restarts == 0 and REBOOT not in fake.received
        assert fake.uploads == ([ENV_NEW] if fault == "ignored" else [ENV_NEW, ENV])


def test_a_damaged_file_that_cannot_be_put_back_is_said_with_what_it_had():
    with with_env(env_fault="damaged-always") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="failed")
        assert "could not be put back" in answer["message"] and said_what_it_had(answer) and fake.restarts == 0
    with with_env(env_fault="unreadable") as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, expect="unverified")
        assert status == 5 and said_what_it_had(answer) and fake.restarts == 0


def test_a_missing_reply_to_the_upload_is_settled_by_reading_the_file():
    with with_env(env_fault="no-reply") as fake:
        run(fake, "set-dest", "--ip", A, *DEST, expect="set")
        assert fake.uploads == [ENV_NEW]


def test_a_download_with_a_wrong_checksum_writes_nothing():
    with with_env(env_fault="bad-checksum") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="no-answer")
        assert "wrong checksum" in answer["message"] and fake.writes() == []


@pytest.mark.parametrize("says_uptime", [True, False])
def test_a_sensor_that_comes_back_with_another_destination_gets_its_file_back(says_uptime):
    with with_env(env_fault="boot-ignores", says_uptime=says_uptime) as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, expect="failed", verify="8")
        assert status == 1 and "was put back" in answer["message"] and "restarted with it" in answer["message"]
        assert fake.uploads == [ENV_NEW, ENV] and fake.env == ENV and fake.restarts == 2
        assert fake.writes() == [UPLOAD, REBOOT, UPLOAD, REBOOT]
        assert answer["after"]["dest"]["ip"] == "239.0.0.91" and answer["verified"] is False and answer["answers_at"] == A
        # The host's own revert comes next, with the address and data port of before: nothing left to do.
        answer, _ = run(fake, "set-dest", "--ip", A, "--dest-ip", "239.0.0.91", "--data-port", "8100", expect="unchanged")
        assert len(fake.uploads) == 2 and any("(8010, 8010) are not the data port" in w for w in answer["warnings"])


def test_a_file_that_cannot_be_put_back_after_the_restart_is_said():
    with with_env(env_fault="boot-ignores-once-taken") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="failed")
        assert "could not be put back" in answer["message"] and said_what_it_had(answer) and fake.restarts == 1


def test_a_sensor_still_answering_before_it_goes_down_is_not_judged(monkeypatch):
    """After `reboot 1` a sensor answers as before for a while: longer than SETTLE here. That is not
    "it came back and says something else"."""
    monkeypatch.setattr(sensor_tool, "SETTLE", 0.1)
    with with_env() as fake:
        monkeypatch.setattr(fake, "_later", lambda action: threading.Timer(0.8, action).start())
        run(fake, "set-dest", "--ip", A, *DEST, expect="set", verify="6")
        assert fake.uploads == [ENV_NEW] and fake.restarts == 1


def test_a_sensor_that_gives_text_for_its_file_while_it_boots_is_asked_again(monkeypatch):
    """The first answers after the restart may be a text such as "busy": the run ended there as unverified, with the new
    file in place and nothing checked or put back."""
    read, texts = sensor_tool.Reader.pcs_env, []

    with with_env() as fake:
        def busy(reader, ip, *wait):
            if fake.restarts and len(texts) < 2:
                texts.append(1)
                raise sensor_tool.NoFile("it answers 'busy'")
            return read(reader, ip, *wait)
        monkeypatch.setattr(sensor_tool.Reader, "pcs_env", busy)
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="set")
        assert len(texts) == 2 and answer["verified"] is True and fake.uploads == [ENV_NEW] and fake.restarts == 1


def test_a_sensor_that_does_not_come_back_or_does_not_restart_is_unverified():
    with with_env(env_fault="stays-away") as fake:
        answer, status = run(fake, "set-dest", "--ip", A, *DEST, expect="unverified", verify="1")
        assert status == 5 and "does not answer" in answer["message"] and said_what_it_had(answer)
        assert answer["after"] is None and answer["answers_at"] is None and answer["reboot"] == "sent"
    with with_env(env_fault="no-restart") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="unverified", verify="1")
        assert fake.uploads == [ENV_NEW] and answer["answers_at"] == A and "says 239.0.0.91" in answer["message"]


def test_what_the_file_had_is_said_also_when_the_connection_is_lost_putting_it_back(monkeypatch):
    with with_env(env_fault="boot-ignores") as fake:
        send, sent = sensor_tool.Writer.put_pcs_env, []

        def lost(writer, ip, content):
            sent.append(content)
            if len(sent) == 2:
                writer.run.out["_wrote"] = True
                raise sensor_tool.NoAnswer("no connection")
            return send(writer, ip, content)
        monkeypatch.setattr(sensor_tool.Writer, "put_pcs_env", lost)
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="unverified")
        assert sent == [ENV_NEW, ENV] and said_what_it_had(answer)


def test_set_dest_says_that_a_restart_loses_the_host_clock():
    with with_env(sources="host") as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, "--dry-run", expect="changes")
        assert sensor_tool.HOST_CLOCK in answer["warnings"]


@pytest.mark.parametrize("before, after", [
    (b"UDP_IP=eth0\nUDP_PORT_DATA=8010\n", b"UDP_IP=127.0.0.1\nUDP_PORT_DATA=9000\nUDP_PORT_STATUS=9000\nUDP_PORT_MESSAGE=9000\n"),
    # commented out (the sensor waits to be asked): the comment stays, and the line comes after it
    (b"A=1\n# UDP_IP=172.168.1.255\nB=2\nUDP_PORT_DATA=1\nUDP_PORT_MESSAGE=2\nUDP_PORT_STATUS=3\n",
     b"A=1\n# UDP_IP=172.168.1.255\nUDP_IP=127.0.0.1\nB=2\nUDP_PORT_DATA=9000\nUDP_PORT_MESSAGE=9000\nUDP_PORT_STATUS=9000\n"),
    # line ends, indents, a comment behind a value, and a last line without its end stay as they are
    (b"\r\n UDP_IP=eth0  # was here\r\nUDP_PORT_DATA=1\r\nUDP_PORT_MESSAGE=2\r\nUDP_PORT_STATUS=3",
     b"\r\n UDP_IP=127.0.0.1  # was here\r\nUDP_PORT_DATA=9000\r\nUDP_PORT_MESSAGE=9000\r\nUDP_PORT_STATUS=9000"),
    (b'X="caf\xe9"\nUDP_IP="1.2.3.4"\nUDP_PORT_DATA=1\nUDP_PORT_MESSAGE=2\n#UDP_PORT_STATUS_LOCAL=8009\nUDP_PORT_STATUS=3\n',
     b'X="caf\xe9"\nUDP_IP=127.0.0.1\nUDP_PORT_DATA=9000\nUDP_PORT_MESSAGE=9000\n#UDP_PORT_STATUS_LOCAL=8009\nUDP_PORT_STATUS=9000\n'),
])
def test_only_the_destination_lines_of_the_file_change(before, after):
    wanted = {"ip": "127.0.0.1", "data_port": 9000, "message_port": 9000, "status_port": 9000}
    edited = sensor_tool.edit_pcs_env(before, wanted)
    assert sorted(edited.splitlines()) == sorted(after.splitlines()) and edited.replace(b"\r\n", b"").count(b"\r") == 0
    kept = [line for line in before.splitlines(keepends=True) if b"UDP_IP=" not in line and b"UDP_PORT_" not in line]
    assert [line for line in edited.splitlines(keepends=True) if b"UDP_IP=" not in line and b"UDP_PORT_" not in line] == kept
    found = sensor_tool.parse_pcs_env(edited)
    assert {name: found[name] for name in wanted} == {name: str(value) for name, value in wanted.items()}
    assert sensor_tool.edit_pcs_env(edited, wanted) == edited


@pytest.mark.parametrize("env", [b"", b"A=1\n", b"UDP_IP=1.2.3.4\nUDP_IP=1.2.3.5\nUDP_PORT_DATA=1\n", b"UDP_IP = 1.2.3.4\n", b"UDP_IP=\n",
                                 b"UDP_IP=$(cat /x)\n", b"\0UDP_IP=1.2.3.4\n"])
def test_a_file_that_is_not_understood_is_left_alone(env):
    with with_env(env=env) as fake:
        answer, _ = run(fake, "set-dest", "--ip", A, *DEST, expect="refused")
        assert "nothing was written" in answer["message"] and fake.writes() == [] and fake.env == env


def test_set_dest_has_time_for_its_restart():
    """180 s unless given: the interface's 60 s is shorter than some of the restarts seen (49-77 s)."""
    words = ["--ip", A, "--driver-stopped"]
    parse = lambda *argv: sensor_tool.parse_arguments(list(argv), sensor_tool.own_defaults).verify_timeout
    assert parse("set-dest", *words, *DEST) == 180 and parse("set-dest", *words, *DEST, "--verify-timeout", "120") == 120
    assert parse("set-net", *words, *NET) == 60


# --- set-ptp ----------------------------------------------------------------------------------------


def test_set_ptp_reads_writes_the_two_keys_reads_back_and_is_idempotent():
    with FakeSeyond(A) as fake:
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, expect="set")
        assert status == 0 and answer["verified"] is True and answer["answers_at"] == A and answer["reboot"] == "none"
        assert answer["changed"] == ["ptp.ptp_automotive", "ptp.time_stamping"] and answer["unsupported"] == []
        assert answer["wanted"] == {"ptp": {"ptp_automotive": 0, "time_stamping": 0}}
        assert answer["before"]["ptp"]["ptp_automotive"] == 1 and answer["before"]["ptp"]["transport"] == "L2"
        assert answer["after"]["ptp"]["ptp_automotive"] == 0 and answer["after"]["ptp"]["transport"] == "UDPv4"
        assert fake.received == ["get_i_config time", "get_status", "set_i_config time ptp_automotive 0", "set_i_config time time_stamping 0",
                                 "get_i_config time", "get_status"]
        assert fake.time == {"ptp_automotive": 0, "time_stamping": 0}
        assert any("time source is host" in w for w in answer["warnings"])  # said: nothing chooses the clock source
        before = len(fake.received)
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, expect="unchanged")
        assert status == 0 and answer["changed"] == [] and answer["verified"] is True
        assert fake.received[before:] == ["get_i_config time", "get_status"] and len(fake.writes()) == 2


def test_set_ptp_changes_only_what_differs():
    with FakeSeyond(A, automotive=0, stamping=1) as fake:
        answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, expect="set")
        assert answer["changed"] == ["ptp.time_stamping"] and fake.writes() == ["set_i_config time time_stamping 0"]


@pytest.mark.parametrize("model, stamping, timescale, writes", [
    ("h", 0, "UTC", ["set_i_config time ptp_automotive 0", "set_i_config time time_stamping 1"]),
    ("w", 1, "TAI", ["set_i_config time ptp_automotive 0", "set_i_config time time_stamping 0"]),
    ("l", 1, "TAI", ["set_i_config time ptp_automotive 0", "set_i_config time time_stamping 0"]),
    ("x", 1, "TAI", ["set_i_config time ptp_automotive 0"]),  # an unknown model's time_stamping is left alone
])
def test_time_stamping_goes_by_the_model_the_sensor_says(model, stamping, timescale, writes):
    with FakeSeyond(A, model=model, stamping=stamping) as fake:
        words = [timescale if word in ("TAI", "UTC") else word for word in PTP]
        answer, _ = run(fake, "set-ptp", "--ip", A, *words, expect="set")
        assert fake.writes() == writes and answer["unsupported"] == []
        assert any("is not one whose time_stamping is known" in w for w in answer["warnings"]) == (model == "x")


def test_l2_and_peer_to_peer_are_unsupported_and_nothing_is_contacted():
    with FakeSeyond(A) as fake:
        for change, setting in ((("UDPv4", "L2"), "ptp.transport"), (("E2E", "P2P"), "ptp.delay_mechanism")):
            words = [change[1] if word == change[0] else word for word in PTP]
            answer, status = run(fake, "set-ptp", "--ip", A, *words, expect="unsupported")
            assert status == 3 and [u["setting"] for u in answer["unsupported"]] == [setting]
            assert answer["sessions"] == {"command": 0, "http": 0, "max_concurrent": 0}
        assert fake.received == [] and fake.requests == []


def test_a_domain_or_timescale_is_unsupported_only_when_another_one_is_asked_for():
    with FakeSeyond(A) as fake:
        words = ["5" if word == "0" else "UTC" if word == "TAI" else word for word in PTP]
        answer, status = run(fake, "set-ptp", "--ip", A, *words, "--dry-run", expect="changes")
        assert sorted(u["setting"] for u in answer["unsupported"]) == ["ptp.domain", "ptp.timescale"] and fake.writes() == []
        answer, status = run(fake, "set-ptp", "--ip", A, *words, expect="set")  # what can be set is set, and the rest is said
        assert status == 0 and sorted(u["setting"] for u in answer["unsupported"]) == ["ptp.domain", "ptp.timescale"]
        answer, _ = run(fake, "set-ptp", "--ip", A, *words, expect="unchanged")
        assert sorted(u["setting"] for u in answer["unsupported"]) == ["ptp.domain", "ptp.timescale"]
        answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, expect="unchanged")  # domain 0 and TAI on a Robin-W: the sensor's own
        assert answer["unsupported"] == []


def test_a_sensor_that_does_not_take_the_time_settings_is_unverified():
    with FakeSeyond(A, takes_time=False) as fake:
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, expect="unverified", verify="0.3")
        assert status == 5 and answer["verified"] is False and answer["answers_at"] == A
        assert "ptp.ptp_automotive" in answer["message"] and len(fake.writes()) == 2


def test_a_sensor_that_stops_answering_after_a_write_is_unverified_not_no_answer():
    fake = FakeSeyond(A)
    with fake:
        fake.takes_time = False
        original = fake._reply

        def reply(text):
            answer = original(text)
            return (answer[0], fake.stop) if text.startswith("set_i_config") else answer
        fake._reply = reply
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, expect="unverified", verify="0.3")
        assert status == 5 and answer["verified"] is False


def test_a_sensor_without_the_time_settings_is_unsupported():
    with FakeSeyond(A, automotive=None, stamping=None) as fake:
        answer, status = run(fake, "set-ptp", "--ip", A, *PTP, expect="unsupported")
        assert status == 3 and [u["setting"] for u in answer["unsupported"]] == ["ptp"] and fake.writes() == []


# --- the clock source: set-time, and set-ptp on a sensor with the source keys ---------------------------
# The fake's `sources` are the [time] keys of the firmwares tried on 2 Dec 2026 (Robin-W rwg-release-2835,
# Falcon K falconk2c-215): ptp_en, ntp_en, gps_pps_en, ntp_server (quoted), and get_time_sync_type over HTTP.


def test_set_time_ntp_writes_the_quoted_server_then_the_source_reads_back_and_is_idempotent():
    with FakeSeyond(A, sources="host") as fake:
        answer, status = run(fake, "set-time", "--ip", A, *NTP, expect="set")
        assert status == 0 and answer["verified"] is True and answer["reboot"] == "none"
        assert fake.writes() == ['set_i_config time ntp_server "127.0.0.1"', "set_i_config time ntp_en 1"]
        assert answer["changed"] == ["time.ntp_server", "time.ntp_en", "time.source"]
        assert answer["before"]["time"]["source"] == "host" and answer["before"]["time"]["ntp_server"] == "10.42.0.21"
        assert answer["after"]["time"] == {"source": "ntp", "ntp_server": "127.0.0.1", "ptp_en": 0, "ntp_en": 1, "gps_pps_en": 0,
                                           "sync": "ntp-locked"}
        assert answer["after"]["ptp"]["clock_source"] == "ntp" and answer["after"]["ptp"]["time_source"] == "ntp"
        assert answer["warnings"] == []
        answer, status = run(fake, "set-time", "--ip", A, *NTP, expect="unchanged")
        assert status == 0 and len(fake.writes()) == 2


def test_set_time_turns_the_other_source_off_first():
    with FakeSeyond(A, sources="ptp") as fake:
        answer, _ = run(fake, "set-time", "--ip", A, *NTP, expect="set")
        assert fake.writes() == ["set_i_config time ptp_en 0", 'set_i_config time ntp_server "127.0.0.1"', "set_i_config time ntp_en 1"]
        assert answer["before"]["time"]["source"] == "ptp" and answer["after"]["time"]["source"] == "ntp"


def test_set_time_host_warns_that_the_clock_is_lost_at_every_restart():
    with FakeSeyond(A, sources="ntp") as fake:
        answer, _ = run(fake, "set-time", "--ip", A, "--source", "host", expect="set")
        assert fake.writes() == ["set_i_config time ntp_en 0"]  # the server is left as it is
        assert answer["after"]["time"]["source"] == "host" and answer["after"]["time"]["ntp_server"] == "10.42.0.21"
        assert any("loses the sensor's time at every restart" in w for w in answer["warnings"])


def test_get_net_warns_about_the_host_source_and_not_about_ntp():
    with FakeSeyond(A, sources="host") as fake:
        answer, _ = run(fake, "get-net", "--ip", A, expect="reported")
        assert answer["after"]["time"]["source"] == "host" and answer["after"]["time"]["sync"] == "host"
        assert any("run NTP from the unit" in w for w in answer["warnings"])
    with FakeSeyond(A, sources="ntp") as fake:
        answer, _ = run(fake, "get-net", "--ip", A, expect="reported")
        assert answer["after"]["time"]["source"] == "ntp" and answer["warnings"] == []


def test_set_time_ptp_makes_ptp_the_source_and_leaves_the_client_settings_to_set_ptp():
    with FakeSeyond(A, sources="host") as fake:
        answer, _ = run(fake, "set-time", "--ip", A, "--source", "ptp", expect="set")
        assert fake.writes() == ["set_i_config time ptp_en 1"] and answer["after"]["time"]["sync"] == "ptp-init"
        assert any("are set-ptp's" in w for w in answer["warnings"])


def test_an_ntp_server_that_does_not_answer_is_set_with_a_warning():
    with FakeSeyond(A, sources="host", ntp_answers=False) as fake:
        answer, status = run(fake, "set-time", "--ip", A, *NTP, expect="set", verify="0.3")
        assert status == 0 and answer["after"]["time"]["sync"] == "ntp-init"
        assert any("not locked to 127.0.0.1" in w and "UDP 123" in w for w in answer["warnings"])


def test_a_server_the_sensor_refuses_fails_and_the_source_is_not_turned_on():
    """Regression, 2 Dec 2026: unquoted, `ntp_server 172.168.1.100` was answered `Invalid command
    parameters.` and NTP was turned on with the old, unreachable server."""
    fake = FakeSeyond(A, sources="host")
    with fake:
        original = fake._reply
        fake._reply = lambda text: ("Invalid command parameters.", None) if "ntp_server" in text else original(text)
        answer, status = run(fake, "set-time", "--ip", A, *NTP, expect="failed")
        assert status == 1 and "refused set_i_config time ntp_server" in answer["message"]
        assert fake.writes() == ['set_i_config time ntp_server "127.0.0.1"'] and fake.time["ntp_en"] == 0


@pytest.mark.parametrize("words, outcome", [
    (["--source", "ntp"], "refused"),
    (["--source", "host", "--ntp-server", "127.0.0.1"], "refused"),
    (["--source", "ntp", "--ntp-server", "ntp.example.invalid"], "refused"),
    (["--source", "gps"], "unsupported"),
    (["--source", "file"], "refused"),
])
def test_set_time_arguments_are_checked_before_anything_is_sent(words, outcome):
    with FakeSeyond(A, sources="host") as fake:
        answer, _ = run(fake, "set-time", "--ip", A, *words, expect=outcome)
        assert answer["sessions"] == {"command": 0, "http": 0, "max_concurrent": 0} and answer["command"] == "set-time"
        assert fake.received == [] and fake.requests == []


def test_set_time_on_a_sensor_without_the_source_keys_is_unsupported():
    with FakeSeyond(A) as fake:
        answer, status = run(fake, "set-time", "--ip", A, *NTP, expect="unsupported")
        assert status == 3 and [u["setting"] for u in answer["unsupported"]] == ["time.source"] and fake.writes() == []


def test_set_time_dry_run_says_what_would_change_and_writes_nothing():
    with FakeSeyond(A, sources="ptp") as fake:
        answer, status = run(fake, "set-time", "--ip", A, *NTP, "--dry-run", expect="changes")
        assert status == 2 and answer["changed"] == ["time.ptp_en", "time.ntp_server", "time.ntp_en", "time.source"]
        assert fake.writes() == []


def test_set_ptp_also_makes_ptp_the_source_where_the_keys_exist():
    with FakeSeyond(A, sources="ntp", automotive=0, stamping=0) as fake:
        answer, _ = run(fake, "set-ptp", "--ip", A, *PTP, expect="set")
        assert fake.writes() == ["set_i_config time ntp_en 0", "set_i_config time ptp_en 1"]
        assert answer["after"]["ptp"]["clock_source"] == "ptp" and answer["after"]["time"]["source"] == "ptp"
        assert not any("no key that chooses it" in w for w in answer["warnings"])
        run(fake, "set-ptp", "--ip", A, *PTP, expect="unchanged")


# --- set-net ----------------------------------------------------------------------------------------


def test_set_net_as_the_real_sensors_answered_stored_then_taken_at_a_restart():
    """Both firmwares tried on 2 Dec 2026: the twelve-number form is taken, the reply asks for a power
    cycle, get_network at the old address says the new values at once, and the address is taken at
    `reboot 1`."""
    with FakeSeyond(A, network_reply="seyond", apply="restart") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert status == 0 and answer["reboot"] == "sent" and answer["answers_at"] == B
        assert fake.writes() == [NUMBERS, "reboot 1"]
        assert answer["after"]["net"] == {"ip": B, "netmask": MASK, "gateway": None}


def test_set_net_moves_the_sensor_reads_back_and_is_idempotent():
    with FakeSeyond(A, apply="live") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert status == 0 and answer["verified"] is True and answer["answers_at"] == B and answer["reboot"] == "none"
        assert answer["changed"] == ["net.ip"]
        assert answer["before"]["net"] == {"ip": A, "netmask": MASK, "gateway": None}
        assert answer["wanted"] == {"net": {"ip": B, "netmask": MASK, "gateway": "0.0.0.0"}}
        assert answer["after"]["net"] == {"ip": B, "netmask": MASK, "gateway": None}
        assert fake.writes() == [NUMBERS]  # the vendor tool's first form, once, and no restart
        assert fake.received[0] == "get_network" and fake.received[1] == NUMBERS
        before = len(fake.received)
        answer, status = run(fake, "set-net", "--ip", B, *NET, expect="unchanged")
        assert status == 0 and answer["changed"] == [] and answer["answers_at"] == B
        assert fake.received[before:] == ["get_network"] and fake.writes() == [NUMBERS]


def test_an_address_that_is_only_stored_is_taken_with_a_restart():
    with FakeSeyond(A, apply="restart") as fake:
        answer, _ = run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert answer["reboot"] == "sent" and answer["answers_at"] == B and answer["verified"] is True
        assert fake.writes() == [NUMBERS, "reboot 1"] and fake.ip == B


def test_no_reboot_leaves_a_stored_address_unverified_and_says_a_restart_is_needed():
    with FakeSeyond(A, apply="restart") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, "--no-reboot", expect="unverified")
        assert status == 5 and answer["reboot"] == "needed" and answer["answers_at"] == A and answer["verified"] is False
        assert fake.writes() == [NUMBERS] and fake.ip == A


def test_the_three_address_form_is_sent_only_after_invalid_command():
    with FakeSeyond(A, numbers=False) as fake:
        answer, _ = run(fake, "set-net", "--ip", A, "--new-ip", B, "--netmask", MASK, "--gateway", "127.0.0.254", expect="set")
        assert fake.writes() == ["set_network 127 0 61 2 255 0 0 0 127 0 0 254", f"set_network {B} {MASK} 127.0.0.254"]
        assert answer["after"]["net"]["gateway"] == "127.0.0.254" and answer["changed"] == ["net.ip", "net.gateway"]
    with FakeSeyond(A, numbers=False) as fake:  # no gateway is "0" in that form, as the vendor's tool sends it
        run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert fake.writes() == [NUMBERS, f"set_network {B} {MASK} 0"]


def test_a_sensor_that_knows_neither_form_is_unsupported():
    with FakeSeyond(A, numbers=False, strings=False) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="unsupported")
        assert status == 3 and [u["setting"] for u in answer["unsupported"]] == ["net"] and fake.ip == A
        assert fake.stored == fake.live


def test_a_sensor_that_keeps_its_old_settings_fails():
    with FakeSeyond(A, apply="never") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="failed")
        assert status == 1 and answer["answers_at"] == A and answer["verified"] is False and "still reports its old settings" in answer["message"]
        assert "reboot 1" not in fake.received


def test_a_sensor_that_answers_nowhere_afterwards_is_unverified():
    with FakeSeyond(A, apply="vanish") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="unverified", verify="0.5")
        assert status == 5 and answer["answers_at"] is None and answer["after"] is None and "neither address" in answer["message"]


def test_a_restart_that_never_brings_the_new_address_is_unverified():
    with FakeSeyond(A, apply="restart", reboots=False) as fake:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="unverified", verify="0.5")
        assert status == 5 and answer["reboot"] == "sent" and answer["answers_at"] == A
        assert fake.received.count("reboot 1") == 1  # sent once, not at every look


def test_an_address_another_sensor_answers_at_is_refused_before_anything_is_sent():
    ports = free_ports()
    with FakeSeyond(A, ports=ports) as fake, FakeSeyond(B, ports=ports, serial="SEY-OTHER-0002") as other:
        answer, status = run(fake, "set-net", "--ip", A, *NET, expect="refused")
        assert status == 1 and "SEY-OTHER-0002" in answer["message"] and fake.writes() == [] and other.received == []


def test_another_sensor_at_the_new_address_afterwards_fails():
    ports = free_ports()
    other = FakeSeyond(B, ports=ports, serial="SEY-OTHER-0002")
    with FakeSeyond(A, ports=ports, apply="vanish", on_set_network=other._listen) as fake:
        try:
            answer, status = run(fake, "set-net", "--ip", A, *NET, expect="failed")
        finally:
            other.stop()
        assert status == 1 and "another sensor answers" in answer["message"] and other.writes() == []


def test_a_netmask_or_gateway_alone_is_set_at_the_same_address():
    with FakeSeyond(A, apply="restart") as fake:
        words = ["--new-ip", A, "--netmask", "255.255.0.0", "--gateway", "127.0.0.254"]
        answer, _ = run(fake, "set-net", "--ip", A, *words, expect="set")
        assert answer["changed"] == ["net.netmask", "net.gateway"] and answer["answers_at"] == A and answer["reboot"] == "none"
        assert any("before its next restart is not known" in w for w in answer["warnings"])
        assert fake.writes() == ["set_network 127 0 61 1 255 255 0 0 127 0 0 254"]
        run(fake, "set-net", "--ip", A, *words, expect="unchanged")
    with FakeSeyond(A, apply="never") as fake:
        answer, _ = run(fake, "set-net", "--ip", A, *words, expect="failed")
        assert answer["answers_at"] == A
    with FakeSeyond(A, apply="vanish") as fake:
        answer, status = run(fake, "set-net", "--ip", A, *words, expect="unverified", verify="0.5")
        assert status == 5 and answer["answers_at"] is None and answer["message"].endswith("it does not answer")


def test_a_sensor_whose_get_network_is_not_understood():
    """Its address can still be moved, and is proven by the same serial number answering at the new
    one; with the address not to change there is nothing to compare, and nothing is sent."""
    with FakeSeyond(A, network_reply="garbage") as fake:
        answer, status = run(fake, "set-net", "--ip", A, "--new-ip", A, "--netmask", MASK, "--gateway", "0.0.0.0", expect="refused")
        assert status == 1 and "nothing was sent" in answer["message"] and fake.writes() == []
        answer, _ = run(fake, "set-net", "--ip", A, *NET, expect="set")
        assert answer["changed"] == ["net.ip", "net.netmask", "net.gateway"] and answer["answers_at"] == B
        assert answer["after"]["net"] == {"ip": B, "netmask": None, "gateway": None}
        assert any("could not be read back" in w for w in answer["warnings"])


def test_set_net_refusals_send_nothing():
    with FakeSeyond(A) as fake:
        for words, why in (
            (["--new-ip", "198.51.100.5", "--netmask", "255.255.255.0", "--gateway", "0.0.0.0"], "this host has no address in"),
            (["--new-ip", B, "--netmask", MASK, "--gateway", "10.0.0.1"], "is not another address of"),
            (["--new-ip", B, "--netmask", MASK, "--gateway", B], "is not another address of"),
            (["--new-ip", "127.255.255.255", "--netmask", MASK, "--gateway", "0.0.0.0"], "network or broadcast address"),
        ):
            for extra in ([], ["--dry-run"]):
                answer, status = run(fake, "set-net", "--ip", A, *words, *extra, expect="refused")
                assert status == 1 and why in answer["message"], answer["message"]
        answer, status = run(fake, "set-net", "--ip", A, "--new-ip", B, "--netmask", "255.0.255.0", "--gateway", "0.0.0.0", expect="refused")
        assert "usage" in answer["message"]
        assert fake.writes() == [] and fake.ip == A


# --- the answer ---------------------------------------------------------------------------------------


def test_the_arguments_metrolla_hostd_gives_are_taken():
    """sensor_program.tool_arguments (metrolla-edge): the model first, the stopped driver, a device
    port for a vendor that has one, then the values and the verify timeout."""
    with FakeSeyond(A) as fake:
        sensor_tool.PORTS.update(command=fake.command_port, http=fake.http_port)
        head = ["--ip", A, "--model", "robin-w", "--driver-stopped"]
        for argv, outcome in (
            (["probe", *head], "reported"),
            (["get-net", *head, "--dev-port", "8010"], "reported"),
            (["set-ptp", *head, *PTP, "--verify-timeout", "120", "--dry-run"], "changes"),
            (["set-dest", *head, *DEST, "--verify-timeout", "120"], "unsupported"),
            (["set-net", *head, *NET, "--verify-timeout", "120", "--dry-run"], "changes"),
        ):
            printed = io.StringIO()
            status = sensor_tool.main(argv, stdout=printed)
            assert hostd_check(status, printed.getvalue(), "seyond", argv[0])["outcome"] == outcome


def test_outcomes_and_exit_statuses_are_the_interfaces():
    assert sensor_tool.EXIT == HOSTD_OUTCOMES and sensor_tool.INTERFACE == 1 and sensor_tool.VENDOR == "seyond"
    assert sensor_tool.COMMANDS == ("probe", "get-net", "set-net", "set-dest", "set-ptp")
    assert set(sensor_tool.blank("seyond")) == KEYS


def test_it_prints_one_json_object_also_for_a_usage_error():
    for argv in ([], ["probe"], ["set-net", "--ip", "not-an-address"], ["explode", "--ip", A], ["probe", "--ip", A, "--frobnicate"],
                 ["set-ptp", "--ip", A, "--transport", "carrier-pigeon"]):
        done = subprocess.run([sys.executable, "-I", str(TOOL), *argv], capture_output=True, text=True, timeout=20, check=False)
        assert done.returncode == 1 and done.stderr == ""
        answer = json.loads(done.stdout)
        assert len(done.stdout.splitlines()) == 1 and set(answer) == KEYS
        assert (answer["sensor_tool"], answer["vendor"], answer["outcome"], answer["exit_code"]) == (1, "seyond", "refused", 1)
        assert answer["message"].startswith("usage:") and answer["sessions"] == {"command": 0, "http": 0, "max_concurrent": 0}


def test_a_fault_of_the_tool_is_one_json_object_too(monkeypatch):
    def broken(_run):
        raise ZeroDivisionError("a fault")
    monkeypatch.setitem(sensor_tool.HANDLERS, "probe", broken)
    answer, status = run(FakeSeyond(A), "probe", "--ip", A, expect="failed")
    assert status == 1 and "ZeroDivisionError" in answer["message"]


def test_it_is_standard_library_python_started_isolated():
    text = TOOL.read_text()
    assert text.startswith("#!/usr/bin/python3 -I\n") and TOOL.stat().st_mode & 0o111
    imports = {line.split()[1].split(".")[0] for line in text.splitlines() if line.startswith(("import ", "from "))}
    assert imports <= {"__future__", "argparse", "hashlib", "http", "ipaddress", "json", "os", "re", "socket", "struct", "sys", "time"}


def test_the_image_installs_it_where_the_host_looks():
    dockerfile = (REPO / "Dockerfile").read_text()
    assert "COPY docker/sensor_tool.py /usr/local/bin/sensor-tool" in dockerfile and "chmod 0755 /usr/local/bin/sensor-tool" in dockerfile
    assert "--entrypoint sensor-tool" in (REPO / "docker" / "smoke" / "smoke.sh").read_text()


def test_the_interface_part_is_the_shared_text():
    """The part between the two marks is the same text in every driver repository's sensor-tool
    (HesaiLidar_ROS_2.0, lslidar_ros2_driver, ouster-ros, this one). A change here is a change there."""
    text = TOOL.read_text()
    start = text.index("# ---- the interface: this part is the same text in every driver repository's sensor-tool")
    shared = text[start:text.index("# ---- Seyond: the two channels")]
    assert hashlib.sha256(shared.encode()).hexdigest() == "a5a54aa59c939cd51e60bef9de6b49de4934e0f8750c52d15cf6d225c6c9ea58"


# --- the sources the tool cites are still what it says ---------------------------------------------------


def sdk(path: str) -> str:
    return (SDK / path).read_text(encoding="utf-8", errors="replace")


def test_the_sdk_still_says_what_the_tool_cites():
    assert "kDefaultLidarPort = 8002" in sdk("src/utils/net_manager.h")
    assert "uint16_t lidar_port = 8010" in sdk("apps/example/demo.cpp")
    common = sdk("src/sdk_common/lidar_communication.cpp")
    for fact in ('"%s %s %s", "get_i_config", section, key', '"[%s]\\n%s = %%lf"', '"%s %s %s %s", "set_i_config", section, key, value',
                 '"reboot %d"', '"time_config=%d up_time=', '"get_status"', '"model: %c"', "w:robinw, l: robine-lite"):
        assert fact in common, fact
    client = sdk("src/sdk_client/lidar_client_communication.cpp")
    for fact in ('"/command/?get_%s"', 'send_get_command_("sn"', 'send_get_command_("model"', 'send_get_command_("fw_version"',
                 'send_get_command_("udp_ports_ip"', '"%d,%d,%d,%32s"', '"udp_ports_ip=%hu,%hu,%hu", port, port, port'):
        assert fact in client, fact
    assert "comm_->set_server_udp_ports_ip(inputParam_.udp_param.udp_port)" in sdk("src/sdk_client/lidar_client.cpp")
    packet = sdk("src/sdk_common/inno_lidar_packet.h")
    for value, name in enumerate(("HOST", "PTP", "GPS", "FILE", "NTP")):
        assert f"INNO_TIME_SYNC_CONFIG_{name} = {value}," in packet
        assert sensor_tool.TIME_SOURCES[value] == name.lower()
    manager = sdk("src/utils/net_manager.cpp")
    assert "buffer[slen] = '\\n';" in manager and "if (reply[i] == '\\n' && reply[i+1] == '\\n')" in manager


def test_the_sdk_still_has_the_file_transfer_the_tool_speaks():
    net = sdk("src/utils/net_manager.cpp")
    receive, send = net[net.index("NetManager::recv_length_buffer("):net.index("NetManager::send_file(")], net[net.index("NetManager::send_file("):]
    for fact in ("len = ntohl(len);", "recv_full_buffer(fd, buff, len, 0)", "sizeof(md5_result_str_remote)"):
        assert fact in receive, fact
    steps = ["send_command_with_fd_v_(fd, NULL, &len, cmd_fmt, valist)", "&total_size_nl", "sendfile(fd, file_fd", "sizeof(md5_result_str.str));", "&ack_len", "total_size != ack_len"]
    assert [send.index(step) for step in steps] == sorted(send.index(step) for step in steps), "command, length, file, checksum, then the reply"
    assert "char str[33];" in sdk("src/utils/md5.h")
    reading = sdk("src/sdk_client/stage_client_read.cpp")
    assert all(f"ports[{i}] = lidar_->udp_ip_ports_.ports[{i}];" in reading for i in range(3)) and "read_udp_(ports[i]," in reading
    script = sdk("apps/tools/check_net/check_net.sh")
    assert "download_internal_file PCS_ENV" in script and "upload_internal_file PCS_ENV" in script and "UDP_IP=" in script


def test_the_vendor_tool_still_has_what_set_network_was_taken_from():
    binary = (SDK / "apps/tools/lidar_util/innovusion_lidar_util").read_bytes()
    assert hashlib.sha256(binary).hexdigest() == "8a3e489bc0865ae497b00b66dfb4bb784c5ada7a14c4e3b5a4ea70f818c1ff3d"
    for text in (b"set_network %u %u %u %u %u %u %u %u %u %u %u %u\0", b"set_network %s %s %s\0", b"Invalid command\0", b"get_network\0",
                 b"set_network <ip> <netmask> [gateway]", b"_Z18handle_set_networkRK11CommandDataiPPKc", b"reboot 1\0"):
        assert text in binary, text
    assert sensor_tool.INVALID.encode() + b"\0" in binary
