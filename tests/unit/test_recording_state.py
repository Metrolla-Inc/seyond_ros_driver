"""Unit tier: the driver's playback-state writer (src/seyond_lidar_ros/src/driver/recording_state.hpp,
C++, no ROS, no SDK), compiled with the host's C++ compiler and driven by
tests/unit/cpp/recording_state_test.cc; and where the driver calls it (read as text: the driver itself
is built only in the image)."""

from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
DRIVER_DIR = REPO / "src" / "seyond_lidar_ros" / "src" / "driver"
HEADER = DRIVER_DIR / "recording_state.hpp"
DRIVER = (DRIVER_DIR / "driver_lidar.cc").read_text()
DRIVER_H = (DRIVER_DIR / "driver_lidar.h").read_text()
YAML_TOOLS = (DRIVER_DIR / "yaml_tools.hpp").read_text()
SDK = REPO / "src" / "seyond_lidar_ros" / "src" / "seyond_sdk" / "src"
STARTED = "2026-12-04T23:10:05Z"


def sdk(path: str) -> str:
    file = SDK / path
    if not file.is_file():
        pytest.fail("the seyond_sdk submodule is not checked out: ABORT, not a pass")
    return file.read_text()


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    compiler = shutil.which("g++") or shutil.which("c++")
    if compiler is None:
        pytest.fail("no C++ compiler (g++) on this runner: the state writer cannot be tested")
    out = tmp_path_factory.mktemp("cpp") / "recording_state_test"
    subprocess.run([compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", str(DRIVER_DIR),
                    str(REPO / "tests/unit/cpp/recording_state_test.cc"), "-o", str(out)], check=True)
    return out


def run(binary, state: Path) -> dict[str, str]:
    lines = subprocess.run([str(binary), str(state)], check=True, capture_output=True,
                           text=True).stdout.splitlines()
    return {line.split(" ", 1)[0]: line.split(" ", 1)[1] for line in lines}


def test_state_file_sequence(binary, tmp_path):
    state = tmp_path / "west.json"
    steps = run(binary, state)
    assert steps["no-loop-yet"] == "0 none"  # nothing written before a loop (the contract wrote the first)
    # The Hesai image's keys and values (HesaiLidar_ROS_2.0 tests/unit/test_recording_state.py).
    assert json.loads(steps["after-loop-1"]) == {"state": "playing", "loops_done": 1, "started_at": STARTED}
    assert json.loads(steps["rate-limited"])["loops_done"] == 1  # at most once a second
    assert json.loads(steps["after-a-second"])["loops_done"] == 2
    assert steps["ended-flag-before"] == "0" and steps["ended-flag-after"] == "1"
    assert json.loads(steps["ended"]) == {"state": "ended", "loops_done": 3, "started_at": STARTED,
                                          "ended_at": "2026-12-04T23:11:05Z"}
    assert steps["still-ended"] == steps["ended"]  # once ended, nothing changes it
    assert steps["rfc3339"] == "1970-01-01T00:00:00Z"
    assert oct(state.stat().st_mode & 0o777) == "0o644"


def test_a_single_play_ends_with_one_loop_done(binary, tmp_path):
    """RECORDING_LOOP=0 (file_rewind 0): no rewind, "playing" is never rewritten, the end counts one play."""
    steps = run(binary, tmp_path / "west.json")
    assert steps["once-before-end"] == "none"
    assert json.loads(steps["once-ended"]) == {"state": "ended", "loops_done": 1, "started_at": STARTED,
                                               "ended_at": "2026-12-04T23:11:05Z"}


def test_no_state_file_writes_nothing(binary, tmp_path):
    steps = run(binary, tmp_path / "west.json")
    assert steps["no-file"] == "1 1"  # still counts and ends; no file, no error
    assert sorted(p.name for p in tmp_path.iterdir()) == ["west.json", "west.json.once"]  # no temporary left


def test_unwritable_directory_is_reported_once_and_does_not_stop(binary, tmp_path):
    if os.getuid() == 0:
        pytest.skip("root writes anywhere")
    directory = tmp_path / "ro"
    directory.mkdir()
    directory.chmod(0o555)
    try:
        result = subprocess.run([str(binary), str(directory / "west.json")], capture_output=True, text=True)
    finally:
        directory.chmod(0o755)
    assert result.returncode == 0
    assert result.stderr.count("seyond-driver: cannot write the recording state file") == 2  # once per writer


def test_the_writer_is_atomic_in_the_same_directory():
    text = HEADER.read_text()
    assert 'const std::string tmp = dir + "/." + base' in text
    assert "fsync(fileno(out))" in text and "std::rename(tmp.c_str(), path_.c_str())" in text


def test_the_sdk_signals_the_end_of_the_last_play_with_read_file_end():
    """The hook's source facts: PcapInput::read_data returns -3 after file_rewind + 1 plays (never with
    -1), and the read stage then sends INNO_MESSAGE_CODE_READ_FILE_END through the message callback,
    which inno_lidar_set_callbacks wires to the driver's; nothing restarts the read stage after it."""
    pcap = sdk("sdk_client/stage_client_read_pcap.cpp")
    assert re.search(r"if \(max_file_rewind_ >= 0\) \{\s*if \(play_round_ >= max_file_rewind_ \+ 1\) \{\s*"
                     r"return -3;", pcap)
    read = sdk("sdk_client/stage_client_read.cpp")
    assert re.search(r"ret = input_->read_data\(\);\s*if \(ret == -3\) \{\s*// reach_file_end\s*"
                     r"lidar_->do_message_callback_fmt\(INNO_MESSAGE_LEVEL_INFO, INNO_MESSAGE_CODE_READ_FILE_END,",
                     read)
    base = sdk("sdk_common/lidar_base.h")
    assert re.search(r"if \(message_callback_external_\) \{\s*\+\+stat_message_packet_sent_;\s*"
                     r"message_callback_external_\(handle_, callback_context_,\s*0,", base)
    assert "inno_lidar_set_callbacks(lidar_handle_, lidar_message_callback_s, lidar_data_callback_s," in DRIVER


def test_the_driver_calls_it_only_for_a_pcap_source():
    assert '#include "recording_state.hpp"' in DRIVER
    assert ('metrolla::RecordingState::Get().Configure(param_.recording_state_file, started_at ? '
            'started_at : "");') in DRIVER
    assert 'std::getenv("METROLLA_RECORDING_STARTED_AT")' in DRIVER
    # Configured in the pcap path only.
    pcap_fn = DRIVER[DRIVER.index("int32_t DriverLidar::pcap_playback_process() {"):]
    pcap_fn = pcap_fn[:pcap_fn.index("\n}\n")]
    assert "RecordingState::Get().Configure(" in pcap_fn
    assert DRIVER.count("RecordingState::Get().Configure(") == 1
    assert re.search(r"if \(code == INNO_MESSAGE_CODE_READ_FILE_END && !from_remote && !param_\.pcap_file\.empty\(\) &&"
                     r"\s*!metrolla::RecordingState::Get\(\)\.Ended\(\)\) \{\s*metrolla::RecordingState::Get\(\)\.End\(\);",
                     DRIVER)
    assert "recording ended (played %d time(s)); the node stays up and publishes nothing" in DRIVER
    assert "const bool from_pcap = !param_.pcap_file.empty();" in DRIVER
    assert re.search(r"if \(from_pcap\) \{\s*metrolla::RecordingState::Get\(\)\.OnFrame\(data\.timestamp / "
                     r"us_in_second_c\);", DRIVER)
    assert re.search(r"if \(from_pcap\) \{\s*lock\.unlock\(\);[^\n]*\n\s*metrolla::RecordingState::Get\(\)\.Poll\(\);",
                     DRIVER)
    # The key: a Metrolla key, absent from the vendor files, so "" (nothing written) there.
    assert 'std::string recording_state_file = "";' in DRIVER_H
    assert ('tmp_config.recording_state_file = lidar_config["lidar"]["recording_state_file"]'
            '.as<std::string>("");') in YAML_TOOLS


def test_frame_timestamps_are_microseconds():
    """OnFrame takes seconds: a recording's frame timestamp is the packets' ts_start_us (TIME_MODE's
    time_source applies to a live sensor only)."""
    assert "frame_data.timestamp = frame_stamp_us();" in DRIVER
    assert re.search(r"if \(!live_time_source_\) \{\s*return frame_start_ts_;", DRIVER)
    assert ("live_time_source_ = param_.pcap_file.empty() && param_.inno_pc_file.empty() && "
            "!param_.replay_rosbag;") in DRIVER
    assert "frame_start_ts_ = pkt->common.ts_start_us;" in DRIVER
    assert "constexpr double us_in_second_c = 1000000.0;" in DRIVER
