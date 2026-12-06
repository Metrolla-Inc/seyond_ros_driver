"""Unit tier: MIN_RANGE and MAX_RANGE (v1.0.4-metrolla.4), contract mode only, live and recording
alike. They render the driver's min_range and max_range (driver_lidar.cc drops a point whose radius is
below min_range or above max_range). Unset, the render is byte for byte what it was before."""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest
import yaml

import seyond_env as s

REPO = Path(__file__).resolve().parents[2]
DRIVER = (REPO / "src" / "seyond_lidar_ros" / "src" / "driver" / "driver_lidar.cc").read_text()
YAML_TOOLS = (REPO / "src" / "seyond_lidar_ros" / "src" / "driver" / "yaml_tools.hpp").read_text()
LIVE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}


@pytest.fixture
def recording_env(tmp_path, monkeypatch):
    (tmp_path / "a.pcap").write_bytes((REPO / "tests" / "regression" / "recordings" / "robin-w.pcap").read_bytes())
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(tmp_path) + "/")
    return dict(LIVE, RECORDING_FILE=s.RECORDINGS_DIR + "a.pcap", RECORDING_FORMAT="pcap")


def lidar(env) -> dict:
    return yaml.safe_load(s.render(s.parse(env)))["lidars"][0]["lidar"]


def problems(env) -> list[str]:
    with pytest.raises(s.Refused) as e:
        s.parse(env)
    return e.value.problems


def test_defaults_render_as_before():
    text = s.render(s.parse(LIVE))
    assert "      max_range: 2000.0\n      min_range: 0.1\n" in text
    assert "MIN_RANGE" not in text and "MAX_RANGE" not in text  # no header line when unset
    st = s.parse(LIVE)
    assert (st.min_range, st.max_range) == (0.1, 2000.0)
    assert st.sources["MIN_RANGE"] == "default" and st.sources["MAX_RANGE"] == "default"


@pytest.mark.parametrize("value,metres,text", [
    ("0.4", 0.4, "0.4"), ("0", 0.0, "0.0"), ("0.0", 0.0, "0.0"), ("1", 1.0, "1.0"), ("0.001", 0.001, "0.001"),
    ("0.40", 0.4, "0.4"), ("150", 150.0, "150.0"), ("1999.999", 1999.999, "1999.999"),
])
def test_min_range_values(value, metres, text):
    li = lidar(dict(LIVE, MIN_RANGE=value))
    assert li["min_range"] == metres and isinstance(li["min_range"], float)
    assert f"      min_range: {text}\n" in s.render(s.parse(dict(LIVE, MIN_RANGE=value)))


@pytest.mark.parametrize("value,metres,text", [
    ("2000", 2000.0, "2000.0"), ("2000.0", 2000.0, "2000.0"), ("150.5", 150.5, "150.5"),
    ("999999.999", 999999.999, "999999.999"), ("0.2", 0.2, "0.2"),
])
def test_max_range_values(value, metres, text):
    li = lidar(dict(LIVE, MAX_RANGE=value))
    assert li["max_range"] == metres and isinstance(li["max_range"], float)
    assert f"      max_range: {text}\n" in s.render(s.parse(dict(LIVE, MAX_RANGE=value)))


def test_live_and_recording_alike(recording_env):
    for env in (LIVE, recording_env):
        li = lidar(dict(env, MIN_RANGE="0.4", MAX_RANGE="2000.0"))
        assert (li["min_range"], li["max_range"]) == (0.4, 2000.0)


def test_header_line_when_set():
    text = s.render(s.parse(dict(LIVE, MIN_RANGE="0.4")))
    assert "# MIN_RANGE 0.4, MAX_RANGE 2000.0: points nearer or farther (metres) are dropped." in text


@pytest.mark.parametrize("name", ["MIN_RANGE", "MAX_RANGE"])
@pytest.mark.parametrize("value", [
    "nan", "NaN", "inf", "-inf", "Infinity", "1e3", "1E3", "0x10", "0.4m", "4 m", " 0.4", "0.4 ", "+0.4",
    ".4", "4.", "0,4", "1_000", "00.4", "01", "0.0001", "1.2345", "1000000", "9" * 400, "zero",
])
def test_not_a_distance(name, value):
    (problem,) = problems(dict(LIVE, **{name: value}))
    assert problem.startswith(f"{name}=") and "is not a distance in metres" in problem
    assert "accepted: a distance in metres >= 0" in problem


@pytest.mark.parametrize("name", ["MIN_RANGE", "MAX_RANGE"])
@pytest.mark.parametrize("value", ["-0.4", "-1", "-0", "-0.0"])
def test_negative_refused(name, value):
    found = problems(dict(LIVE, **{name: value}))
    assert any(p.startswith(f"{name}=") and "is negative" in p for p in found), found


@pytest.mark.parametrize("name", ["MIN_RANGE", "MAX_RANGE"])
def test_empty_refused(name):
    (problem,) = problems(dict(LIVE, **{name: ""}))
    assert problem.startswith(f"{name} is set but empty; accepted: a distance in metres")


@pytest.mark.parametrize("env,needle", [
    ({"MIN_RANGE": "10", "MAX_RANGE": "5"}, "MIN_RANGE '10' is not below MAX_RANGE '5'"),
    ({"MIN_RANGE": "5", "MAX_RANGE": "5.0"}, "MIN_RANGE '5' is not below MAX_RANGE '5.0'"),
    ({"MIN_RANGE": "2000"}, "MIN_RANGE '2000' is not below MAX_RANGE 2000.0 (the default)"),
    ({"MAX_RANGE": "0.1"}, "MIN_RANGE 0.1 (the default) is not below MAX_RANGE '0.1'"),
    ({"MAX_RANGE": "0"}, "MIN_RANGE 0.1 (the default) is not below MAX_RANGE '0'"),
])
def test_min_must_be_below_max(env, needle):
    (problem,) = problems(dict(LIVE, **env))
    assert problem.startswith(needle) and "accepted: MIN_RANGE < MAX_RANGE" in problem


def test_a_bad_value_is_not_compared():
    (problem,) = problems(dict(LIVE, MIN_RANGE="x", MAX_RANGE="0.05"))
    assert problem.startswith("MIN_RANGE='x'")


@pytest.mark.parametrize("name,hint", [
    ("MIN_RANG", "MIN_RANGE"), ("MAX_RANGES", "MAX_RANGE"), ("MIN_DISTANCE", "MIN_RANGE"),
    ("MAX_DISTANCE", "MAX_RANGE"),
])
def test_did_you_mean(name, hint):
    found = problems(dict(LIVE, **{name: "1"}))
    match = [p for p in found if p.startswith(f"{name} is not a variable this image knows")]
    assert match and f"did you mean {hint}?" in match[0], found
    assert "MIN_RANGE, MAX_RANGE" in match[0]  # in the accepted list


def test_names_outside_the_prefixes_pass_through():
    """Not under a strict prefix: passed through, like any other variable."""
    assert s.parse(dict(LIVE, MINRANGE="1")).min_range == 0.1


def test_strict_prefixes_and_lists_name_both():
    assert "MIN_" in s.STRICT_PREFIXES and "MAX_" in s.STRICT_PREFIXES
    assert "MIN_RANGE" in s.OPTIONAL and "MAX_RANGE" in s.OPTIONAL
    assert set(s.ACCEPTED) >= {"MIN_RANGE", "MAX_RANGE", "RECORDING_STATE_FILE"}
    assert set(s.ACCEPTED) == set(s.REQUIRED + s.OPTIONAL)


def test_check_json(capsys):
    assert s.main(["check", "--json"], dict(LIVE, MIN_RANGE="0.4")) == 0
    j = json.loads(capsys.readouterr().out)
    assert (j["min_range"], j["max_range"]) == (0.4, 2000.0)
    assert (j["lidar"]["min_range"], j["lidar"]["max_range"]) == (0.4, 2000.0)
    assert j["sources"]["MIN_RANGE"] == "env" and j["sources"]["MAX_RANGE"] == "default"
    assert yaml.safe_load(j["config_yaml"])["lidars"][0]["lidar"]["min_range"] == 0.4


def test_every_accepted_value_renders_a_float_yaml_reads_back():
    """At most three decimals and 999999.999: repr() never uses an exponent, so the YAML is a plain
    decimal float (yaml-cpp reads it with as<double>; PyYAML would read '1e-05' as a string)."""
    for value in ("0", "0.001", "0.009", "0.1", "123456.789", "999999.999"):
        text = s.yaml_scalar(float(value))
        assert re.fullmatch(r"[0-9]+\.[0-9]+", text), text
        assert isinstance(yaml.safe_load(text), float)


def test_driver_reads_and_applies_them():
    assert 'tmp_config.max_range = lidar_config["lidar"]["max_range"].as<double>(2000.0);' in YAML_TOOLS
    assert 'tmp_config.min_range = lidar_config["lidar"]["min_range"].as<double>(0.1);' in YAML_TOOLS
    assert "if (point_ptr->radius > param_.max_range || point_ptr->radius < param_.min_range) {" in DRIVER
