"""Past bugs of this image, pinned so they cannot come back in contract mode (TESTS.md lists the
legacy ones, tested by tests/test_*.py).

1. continue_live: false made a deaf node (one connection attempt); TCP data has no mid-run
   reconnect since the 2026-08-31 vendor sync. The contract always renders continue_live: true and
   UDP data (udp_port = DATA_PORT >= 1024), for any environment it accepts.
2. DUAL_LIDAR was read as always true (v1.0.5-dual). The contract accepts only false values.
3. The rendered configuration must be the file the node reads: seyond_node takes config_path from
   its ROS parameter, and the contract passes the file it wrote.
4. Legacy mode must not change (the fleets): with the switch unset, RECORDING_* are ignored exactly
   as the released image ignores them (passed through to the command, unused), whatever their
   value; tests/legacy/cases/customer-b-retail-recording-vars.env holds the released entrypoint's record.
5. The SDK's pcap reader (PcapInput) misreads what it cannot read in silence, and retries a file it
   cannot open at once and for ever (a busy, deaf node): the contract checks the file first and
   never starts the driver on a missing, unreadable, pcapng, big-endian or wrong-port recording.
6. A recording did not replay as live did (Lane 4's 2.3.3 parity inventory): the release's live path
   (metrolla-edge's legacy config.yaml.j2) drops points nearer than 0.4 m, the contract always
   rendered min_range 0.1. MIN_RANGE / MAX_RANGE render the same keys, live and recording alike, and
   legacy mode ignores them (as it ignores RECORDING_STATE_FILE).
"""

from __future__ import annotations

import itertools
from pathlib import Path

import pytest
import yaml

import seyond_env as s
from harness import run

REPO = Path(__file__).resolve().parents[2]
RECORDINGS = Path(__file__).resolve().parent / "recordings"
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}


def test_bug1_continue_live_and_udp_for_every_accepted_environment():
    options = {
        "SENSOR_ID": [None, "east"], "DATA_PORT": [None, "1024", "8011", "65535"],
        "DEVICE_PORT": [None, "8010"], "TIME_MODE": [None, "ptp"], "DUAL_LIDAR": [None, "", "false"],
    }
    count = 0
    for values in itertools.product(*options.values()):
        env = dict(BASE)
        env.update({k: v for k, v in zip(options, values) if v is not None})
        lidar = yaml.safe_load(s.render(s.parse(env)))["lidars"][0]["lidar"]
        assert lidar["continue_live"] is True
        assert lidar["udp_port"] >= 1024 and lidar["inno_pc_file"] == "" and lidar["pcap_file"] == ""
        count += 1
    assert count == 2 * 4 * 2 * 2 * 3


def test_bug1_recordings_also_render_udp_and_continue_live(monkeypatch):
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(RECORDINGS) + "/")
    for extra in ({}, {"RECORDING_LOOP": "0"}, {"SENSOR_IP": "172.168.1.10", "SENSOR_ID": "east"}):
        env = dict(BASE, RECORDING_FILE=s.RECORDINGS_DIR + "robin-w.pcap", RECORDING_FORMAT="pcap")
        env.pop("SENSOR_IP")
        env.update(extra)
        lidar = yaml.safe_load(s.render(s.parse(env)))["lidars"][0]["lidar"]
        assert lidar["continue_live"] is True and lidar["udp_port"] == 8010
        assert lidar["pcap_file"] == s.RECORDINGS_DIR + "robin-w.pcap" and lidar["inno_pc_file"] == ""


@pytest.mark.parametrize("extra", [
    {"RECORDING_FILE": "/var/lib/metrolla/recordings/robin-w.pcap", "RECORDING_FORMAT": "pcap"},
    {"RECORDING_FILE": "/var/lib/metrolla/recordings/robin-w.pcapng", "RECORDING_FORMAT": "pcapng",
     "RECORDING_LOOP": "yes", "RECORDING_METADATA": "x"},
    {"MIN_RANGE": "0.4", "MAX_RANGE": "2000.0",
     "RECORDING_STATE_FILE": "/run/metrolla/recording-state/dock_west.json"},
    {"MIN_RANGE": "-1", "MAX_RANGE": "nan", "RECORDING_STATE_FILE": "/tmp/x"},
])
@pytest.mark.parametrize("switch", [None, "0", ""])
def test_bug4_legacy_mode_ignores_recording_variables(extra, switch):
    env = {"ROS_LOCALHOST_ONLY": "1", **extra}
    if switch is not None:
        env["METROLLA_DRIVER_CONTRACT"] = switch
    argv = ["ros2", "launch", "seyond", "start_with_config.py"]
    record = run(REPO / "entrypoint.sh", env, argv)
    assert record["exit"] == 0 and record["stdout"] == "" and record["stderr"] == ""
    assert record["exec"]["argv"] == argv  # the vendor launch, never the contract
    for key, value in extra.items():
        assert record["exec"]["env"][key] == value
    assert record["launch_config"].endswith("/share/seyond/config.yaml")


@pytest.mark.parametrize("name,data", [
    ("missing.pcap", None),
    ("robin-w.pcapng", "robin-w.pcapng"),
    ("big-endian.pcap", b"\xa1\xb2\xc3\xd4" + bytes(20)),
    ("robin-w.pcap", "robin-w.pcap"),  # with DATA_PORT 8011: every packet would be dropped
])
def test_bug5_the_driver_never_starts_on_a_recording_it_cannot_read(monkeypatch, tmp_path, name, data):
    root = tmp_path / "recordings"
    root.mkdir()
    if isinstance(data, str):
        (root / name).write_bytes((RECORDINGS / data).read_bytes())
    elif data is not None:
        (root / name).write_bytes(data)
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(root) + "/")
    monkeypatch.setattr(s.os, "execve", lambda *a: pytest.fail("the driver must not start"))
    env = dict(BASE, RECORDING_FILE=s.RECORDINGS_DIR + name, RECORDING_FORMAT="pcap",
               DATA_PORT="8011", SEYOND_RUN_DIR=str(tmp_path / "run"))
    assert s.main(["run"], env) == 1
    assert not (tmp_path / "run").exists()


@pytest.mark.parametrize("value", ["1", "true", "True", "yes", "on"])
def test_bug2_dual_lidar_true_is_refused(value):
    with pytest.raises(s.Refused):
        s.parse(dict(BASE, DUAL_LIDAR=value))


def test_bug3_the_node_reads_the_rendered_file(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(s.os, "execve", lambda path, argv, envp: calls.append(argv))
    env = dict(BASE, FRAME_ID="seyond_east", SEYOND_RUN_DIR=str(tmp_path), ROS_HOME=str(tmp_path))
    s.main(["run"], env)
    (argv,), = [calls]
    assert argv[argv.index("-p") + 1] == f"config_path:={tmp_path}/config.yaml"
    assert 'frame_id: "seyond_east"' in (tmp_path / "config.yaml").read_text()


def test_switch_dispatch_through_the_entrypoint():
    record = run(REPO / "entrypoint.sh", dict(BASE), ["ros2", "launch", "seyond", "start_with_config.py"])
    assert record["exit"] == 0 and record["stdout"] == "" and record["stderr"] == ""
    assert record["exec"]["argv"] == ["contract-entrypoint.sh", "ros2", "launch", "seyond",
                                      "start_with_config.py"]


def test_images_without_the_contract_refuse_the_switch(tmp_path):
    """The -hb image copies entrypoint.sh but not docker/; the -unified image has the same block
    in entrypoint-unified.sh. Simulated by removing the contract script from the sandbox."""
    script = tmp_path / "entrypoint.sh"
    script.write_text((REPO / "entrypoint.sh").read_text().replace(
        "/opt/metrolla/seyond/docker/contract-entrypoint.sh", str(tmp_path / "absent.sh")))
    record = run(script, dict(BASE), [])
    assert record["exit"] == 1 and record["exec"] is None
    assert record["stderr"].startswith("seyond-driver: refusing to start: METROLLA_DRIVER_CONTRACT=1 is set")


@pytest.mark.parametrize("ranges", [{"MIN_RANGE": "0.4", "MAX_RANGE": "2000.0"}, {"MIN_RANGE": "1.5"},
                                    {"MAX_RANGE": "120"}])
def test_bug6_a_recording_renders_live_ranges(monkeypatch, ranges):
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(RECORDINGS) + "/")
    live = yaml.safe_load(s.render(s.parse(dict(BASE, **ranges))))["lidars"][0]["lidar"]
    env = dict(BASE, RECORDING_FILE=s.RECORDINGS_DIR + "robin-w.pcap", RECORDING_FORMAT="pcap", **ranges)
    recording = yaml.safe_load(s.render(s.parse(env)))["lidars"][0]["lidar"]
    for key in ("min_range", "max_range"):
        assert recording[key] == live[key]
    for name, value in ranges.items():
        assert live[name.lower()] == float(value)
