"""Unit tier: the clouds' time source (TIME_MODE -> the driver key time_source) and the rate limit of
the sensor's relayed PTP lines. src/seyond_lidar_ros/src/driver/time_source.hpp is compiled with the
host's C++ compiler (no ROS, no SDK) and driven by tests/unit/cpp/time_source_test.cc with explicit
clock values; the driver's use of it and the SDK facts it rests on are read as text (the driver
itself is built only in the image)."""

from __future__ import annotations

import re
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

import seyond_env as s

REPO = Path(__file__).resolve().parents[2]
DRIVER_DIR = REPO / "src" / "seyond_lidar_ros" / "src" / "driver"
HEADER = (DRIVER_DIR / "time_source.hpp").read_text()
DRIVER = (DRIVER_DIR / "driver_lidar.cc").read_text()
DRIVER_H = (DRIVER_DIR / "driver_lidar.h").read_text()
YAML_TOOLS = (DRIVER_DIR / "yaml_tools.hpp").read_text()
ADAPTER = (DRIVER_DIR / "ros2_driver_adapter.hpp").read_text()
SDK = REPO / "src" / "seyond_lidar_ros" / "src" / "seyond_sdk" / "src"
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}
HOST_US = 1796795245000000  # 2026-12-09T05:47:25Z


def sdk(path: str) -> str:
    file = SDK / path
    if not file.is_file():
        pytest.fail("the seyond_sdk submodule is not checked out: ABORT, not a pass")
    return file.read_text()


@pytest.fixture(scope="module")
def steps(tmp_path_factory) -> dict[str, str]:
    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.fail("no C++ compiler (g++) on this runner: the time source cannot be tested")
    out = tmp_path_factory.mktemp("cpp") / "time_source_test"
    subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(DRIVER_DIR),
                    str(REPO / "tests/unit/cpp/time_source_test.cc"), "-o", str(out)], check=True)
    lines = subprocess.run([str(out)], check=True, capture_output=True, text=True).stdout.splitlines()
    return {line.split(" ", 1)[0]: line.split(" ", 1)[1] for line in lines}


def stamp(steps, name) -> tuple[int, str, int]:
    us, source, changed = steps[name].split()
    return int(us), source, int(changed)


# ------------------------------------------------------------------ "synced": the SDK's packet field


def test_synced_means_a_locked_sync_type_and_a_time_after_2000(steps):
    """Only GPS_LOCKED (4), PTP_LOCKED (7) and NTP_LOCKED (11) with a time after 2000-01-01 are synced.
    A real Robin E1X without a grandmaster sent 14 (PTP_LOST) with a 1970 time; a real Robin-W on NTP
    sent 11 (NTP_LOCKED) with the right UTC time (TESTS.md, "TIME_MODE")."""
    synced = {int(k.split("-")[1]): v for k, v in steps.items() if k.startswith("synced-") and k[7].isdigit()}
    assert len(synced) == 16
    assert {t for t, v in synced.items() if v == "1 0"} == {4, 7, 11}
    assert all(v == "0 0" for t, v in synced.items() if t not in (4, 7, 11))  # never with a 1970 time
    assert steps["synced-year-2000"] == "1 0"  # 2000-01-01T00:00:00Z counts, a microsecond before does not
    assert steps["synced-14-PTP_LOST"] == "0 0" and steps["synced-11-NTP_LOCKED"] == "1 0"


def test_sync_type_is_the_sdks_packet_header_field():
    """Every data packet's InnoCommonHeader carries timestamp_sync_type, a 4-bit enum InnoTimeSyncType
    (the high nibble of byte 14 on little-endian hosts, as the SDK's Wireshark dissector reads it)."""
    packet = sdk("sdk_common/inno_lidar_packet.h")
    assert re.search(r"uint8_t source_id : 4;\s+/\* up to 16 different LiDAR source \*/\s*"
                     r"uint8_t timestamp_sync_type : 4; /\* enum InnoTimeSyncType\s*\*/\s*"
                     r"uint8_t lidar_type;", packet)
    assert re.search(r"InnoTimestampUs ts_start_us; /\* epoch time of start of frame, in micro-sec \*/", packet)
    enum = packet[packet.index("enum InnoTimeSyncType {"):]
    enum = enum[:enum.index("};")]
    values = dict(re.findall(r"INNO_TIME_SYNC_TYPE_(\w+) = (\d+)", enum))
    names = re.search(r"static const char \*const names\[\] = \{(.*?)\};", HEADER, re.S).group(1)
    assert [int(values[n]) for n in re.findall(r'"(\w+)"', names)] == list(range(16))
    assert (values["GPS_LOCKED"], values["PTP_LOCKED"], values["NTP_LOCKED"]) == ("4", "7", "11")
    assert "constexpr unsigned kSyncGpsLocked = 4;" in HEADER
    assert "constexpr unsigned kSyncPtpLocked = 7;" in HEADER
    assert "constexpr unsigned kSyncNtpLocked = 11;" in HEADER
    assert "constexpr double kYear2000Us = 946684800.0 * 1e6;" in HEADER
    wireshark = (SDK.parent / "apps/tools/innovusion_wireshark_plugin/innovusion.lua").read_text()
    assert 'ProtoField.uint16("Innovusion","timestamp_sync_type",base.DEC, type_time_sync, 0x00F0' in wireshark


# ------------------------------------------------------------------ the stamps


def test_parse_takes_the_three_names_only(steps):
    assert steps["parse-auto"] == "1 auto" and steps["parse-host"] == "1 host" and steps["parse-sensor"] == "1 sensor"
    for bad in ("ptp", "AUTO", "empty"):
        assert steps[f"parse-{bad}"] == "0 host"  # refused, the value left as it was


def test_auto_unsynced_sensor_is_stamped_with_the_host_clock(steps):
    """The certification finding: an unsynced Robin E1X stamped every cloud 1970 + its uptime."""
    assert stamp(steps, "auto-unsynced-1") == (HOST_US, "host", 1)
    assert stamp(steps, "auto-unsynced-2") == (HOST_US + 100000, "host", 0)


def test_auto_synced_sensor_is_stamped_as_before(steps):
    """A synced sensor's clouds carry exactly the sensor's ts_start_us, as the vendor driver stamps."""
    assert stamp(steps, "auto-synced-1") == (HOST_US - 2500, "sensor", 1)
    assert stamp(steps, "auto-synced-2") == (HOST_US - 2500 + 100000, "sensor", 0)


def test_stamps_never_go_back_when_the_source_changes(steps):
    # host -> sensor: the sensor's frame start is 30 ms before the last host stamp: last + 1 ms.
    assert stamp(steps, "lock-1") == (HOST_US, "host", 1)
    assert stamp(steps, "lock-2") == (HOST_US + 1000, "sensor", 1)
    assert stamp(steps, "lock-3") == (HOST_US + 70000, "sensor", 0)  # then the sensor's own time
    # sensor -> host, the host 150 ms behind: last + 1 ms, then the host clock.
    assert stamp(steps, "lose-1") == (HOST_US + 150000, "sensor", 1)
    assert stamp(steps, "lose-2") == (HOST_US + 151000, "host", 1)
    assert stamp(steps, "lose-3") == (HOST_US + 200000, "host", 0)


def test_locked_with_a_1970_time_is_not_synced(steps):
    assert stamp(steps, "locked-1970") == (HOST_US, "host", 1)


def test_host_and_sensor_modes_never_switch(steps):
    assert stamp(steps, "host-1") == (HOST_US, "host", 1)
    assert stamp(steps, "host-2") == (HOST_US + 100000, "host", 0)
    assert stamp(steps, "sensor-1") == (1392540155, "sensor", 1)  # 1970 + 23 min: the vendor behaviour
    assert stamp(steps, "sensor-2") == (HOST_US - 2500, "sensor", 0)


# ------------------------------------------------------------------ the driver's use


def test_each_frame_start_records_the_host_time_and_the_sync_type():
    """Every place a frame's ts_start_us is taken also records the host clock and the sync type."""
    assert DRIVER.count("frame_start_ts_ = pkt->common.ts_start_us;") == 3
    assert len(re.findall(r"frame_start_ts_ = pkt->common\.ts_start_us;\s*begin_frame\(pkt\);", DRIVER)) == 3
    body = DRIVER[DRIVER.index("void DriverLidar::begin_frame(const InnoDataPacket *pkt) {"):]
    body = body[:body.index("\n}\n")]
    assert "std::chrono::system_clock::now().time_since_epoch()" in body
    assert "frame_sync_type_ = pkt->common.timestamp_sync_type;" in body


def test_only_a_live_sensor_uses_the_time_source():
    """A pcap, inno_pc or rosbag source keeps the recorded time (RECORDING_STAMPS decides)."""
    assert ("live_time_source_ = param_.pcap_file.empty() && param_.inno_pc_file.empty() && "
            "!param_.replay_rosbag;") in DRIVER
    body = DRIVER[DRIVER.index("double DriverLidar::frame_stamp_us() {"):]
    body = body[:body.index("\n}\n")]
    assert re.search(r"if \(!live_time_source_\) \{\s*return frame_start_ts_;", body)
    assert "frame_stamper_.Next(frame_start_ts_, frame_host_ts_, frame_sync_type_);" in body
    assert "frame_data.timestamp = frame_stamp_us();" in DRIVER
    # The ROS 2 adapter's frameStampNs passes a live stamp through (stamp_host_time is recording only).
    assert re.search(r"if \(!lidar_config_\.stamp_host_time\) \{\s*return recorded_ns;", ADAPTER)


def test_a_change_of_source_is_logged_once_per_direction_a_minute():
    body = DRIVER[DRIVER.index("double DriverLidar::frame_stamp_us() {"):]
    body = body[:body.index("\n}\n")]
    assert re.search(r"if \(stamp\.changed &&\s*time_source_log_limiter_\.Allow\(stamp\.sensor \? \"sensor\" : "
                     r"\"host\"", body)
    assert "the sensor is not synced (time sync %s" in body


def test_the_key_is_read_with_auto_as_the_default():
    """Absent (the vendor files, the fleets' config.yaml, start.py parameters) means auto."""
    assert 'std::string time_source = "auto";' in DRIVER_H
    assert 'tmp_config.time_source = lidar_config["lidar"]["time_source"].as<std::string>("auto");' in YAML_TOOLS
    assert 'node_ptr_->get_parameter_or<std::string>("time_source", lidar_config.time_source, "auto");' in ADAPTER
    assert re.search(r"if \(!metrolla::ParseTimeSource\(param_\.time_source, &time_source\)\) \{\s*"
                     r"inno_log_error\(\"%s, time_source '%s' is not auto, host or sensor: using auto\"", DRIVER)


# ------------------------------------------------------------------ the contract: TIME_MODE


@pytest.mark.parametrize("mode,source", [(None, "auto"), ("auto", "auto"), ("AUTO", "auto"), ("host", "host"),
                                         ("Host", "host"), ("sensor", "sensor"), ("ptp", "sensor"),
                                         ("gps", "sensor"), ("ntp", "sensor")])
def test_time_mode_renders_time_source(mode, source):
    env = dict(BASE, **({"TIME_MODE": mode} if mode else {}))
    st = s.parse(env)
    lidar = yaml.safe_load(s.render(st))["lidars"][0]["lidar"]
    assert lidar["time_source"] == source
    assert s.describe(st)["lidar"]["time_source"] == source
    assert st.time_mode == (mode or "auto").lower()


@pytest.mark.parametrize("value", ["tai", "utc", "pps", "host-time", "0"])
def test_other_time_modes_are_refused(value):
    with pytest.raises(s.Refused) as err:
        s.parse(dict(BASE, TIME_MODE=value))
    (problem,) = err.value.problems
    assert problem.startswith(f"TIME_MODE='{value}' is not a time mode; accepted, any case: auto (the default")


def test_the_header_says_what_the_stamps_are():
    assert "# TIME_MODE auto: the sensor's clock while its packets say it is synced" in s.render(s.parse(BASE))
    assert "# TIME_MODE host: this host's clock at each frame's first packet." in \
        s.render(s.parse(dict(BASE, TIME_MODE="host")))
    assert "# TIME_MODE ptp: the sensor's own clock, as the vendor driver (an unsynced sensor stamps from 1970)" in \
        s.render(s.parse(dict(BASE, TIME_MODE="ptp")))


# ------------------------------------------------------------------ the sensor's PTP lines


def test_ptp_lines_are_logged_first_then_once_a_minute(steps):
    """A real Robin E1X without a grandmaster relayed "Waiting for ptp4l..." once a second: in 150 s the
    driver now logs 3 of them (at 0, 60 and 120 s), each later one with the 59 held back."""
    logged, at = steps["limiter-150s"].split()
    assert logged == "3" and at == "0:0,60:59,120:59,"
    assert steps["limiter-other-kind"] == "1 0"  # another kind is logged at once
    assert steps["limiter-max-keys"] == "1110 1"  # past max_keys, new kinds share one entry


def test_ptp_line_kind_ignores_the_sensors_time_and_numbers(steps):
    assert steps["key-waiting"] == "1 :# Waiting for ptp#l..."
    assert steps["key-same"] == "1"  # the same line a second later is the same kind
    assert steps["key-master"] == "1 :# selected local clock #c#e#.fffe.#d# as best master"
    assert steps["key-other"] == "00 unchanged"  # not a ptp4l line: logged as before


def test_the_message_callback_limits_only_the_sensors_ptp_warnings():
    body = DRIVER[DRIVER.index("void DriverLidar::lidar_message_callback(uint32_t from_remote,"):]
    body = body[:body.index("\n}\n")]
    assert re.search(r"if \(level == INNO_MESSAGE_LEVEL_WARNING\) \{.*?std::string ptp_key;\s*"
                     r"if \(from_remote && metrolla::PtpRelayKey\(msg, &ptp_key\)\) \{\s*uint64_t held = 0;\s*"
                     r"if \(!ptp_log_limiter_\.Allow\(ptp_key, std::chrono::steady_clock::now\(\), &held\)\) \{\s*"
                     r"return;\s*\}", body, re.S)
    assert re.search(r'sensor PTP line: repeats are logged at most once a "\s*"minute; %llu held back since the last\)"',
                     body)
    # Every other warning and every error is logged as before.
    assert body.count('inno_log_warning("%s%s level=%d, code=%d, message=%s", remote, '
                      'inno_log_header_g[level], level, code, msg);') == 1
    assert 'inno_log_error("%s%s level=%d, code=%d, message=%s", remote, inno_log_header_g[level], level, ' \
           'code, msg);' in body
    assert 'static const char kTag[] = "[FROM_PTP4L]";' in HEADER
    assert "explicit RepeatLimiter(Clock::duration period = std::chrono::seconds(60)" in HEADER
