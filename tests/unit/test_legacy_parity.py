"""Unit tier: a recording replays exactly as live does (owner's rule; Lane 4's 2.3.3 parity
inventory, "Seyond" table). The settings the inventory marks "image-baked, equal today" are not
contract variables: the contract renders them from its own defaults (seyond_env.py COMMON_PARAMS and
LIDAR_PARAMS), and the legacy live path renders them from the vendor configuration this repo ships
(src/seyond_lidar_ros/config/config.yaml, which start_with_config.py loads, and two-config.yaml for
DUAL_LIDAR). This test pins each contract default to those files, in a live render and in a
recording render, so neither side can drift alone.

min_range and max_range are contract variables from v1.0.4-metrolla.4 (MIN_RANGE, MAX_RANGE;
tests/unit/test_ranges.py). Their defaults stay the contract's (config.yaml's 0.1 and 2000.0);
metrolla-edge's legacy template renders min_range 0.4, so its recording path sets MIN_RANGE (that
parity test is in metrolla-edge).
"""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml

import seyond_env as s

REPO = Path(__file__).resolve().parents[2]
CONFIG = REPO / "src" / "seyond_lidar_ros" / "config"
VENDOR = yaml.safe_load((CONFIG / "config.yaml").read_text())
TWO = yaml.safe_load((CONFIG / "two-config.yaml").read_text())
LIVE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}

# The parity inventory's "image-baked, equal today" rows.
LIDAR_KEYS = ("reflectance_mode", "multiple_return", "coordinate_mode", "aggregate_num",
              "enable_falcon_ring", "packet_mode", "continue_live")
COMMON_KEYS = ("log_level",)
# What the legacy files hold today (read from them above too): if a vendor sync changes one, this
# test fails and the change is a decision, not a drift.
EXPECTED = {"reflectance_mode": True, "multiple_return": 1, "coordinate_mode": 3, "aggregate_num": 20,
            "enable_falcon_ring": False, "packet_mode": False, "continue_live": True, "log_level": "info"}


@pytest.fixture
def recording_env(tmp_path, monkeypatch):
    (tmp_path / "a.pcap").write_bytes((REPO / "tests" / "regression" / "recordings" / "robin-w.pcap").read_bytes())
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(tmp_path) + "/")
    return dict(LIVE, RECORDING_FILE=s.RECORDINGS_DIR + "a.pcap", RECORDING_FORMAT="pcap")


def rendered(env) -> dict:
    return yaml.safe_load(s.render(s.parse(env)))


def legacy_lidars() -> list[tuple[str, dict]]:
    out = [("config.yaml", VENDOR["lidars"][0]["lidar"])]
    out += [(f"two-config.yaml lidar {n + 1}", entry["lidar"]) for n, entry in enumerate(TWO["lidars"])]
    return out


@pytest.mark.parametrize("key", LIDAR_KEYS)
def test_lidar_default_equals_the_legacy_configuration(key, recording_env):
    contract = dict(s.LIDAR_PARAMS)[key]
    for name, legacy in legacy_lidars():
        assert legacy[key] == contract, (key, name, legacy[key], contract)
        assert type(legacy[key]) is type(contract), (key, name)
    assert contract == EXPECTED[key]
    for env in (LIVE, recording_env):  # live and recording render the same value
        value = rendered(env)["lidars"][0]["lidar"][key]
        assert value == contract and type(value) is type(contract), (key, value)


@pytest.mark.parametrize("key", COMMON_KEYS)
def test_common_default_equals_the_legacy_configuration(key, recording_env):
    contract = dict(s.COMMON_PARAMS)[key]
    assert VENDOR["common"][key] == contract and TWO["common"][key] == contract
    assert contract == EXPECTED[key]
    for env in (LIVE, recording_env):
        assert rendered(env)["common"][key] == contract


def test_every_inventory_row_is_pinned():
    assert set(LIDAR_KEYS) | set(COMMON_KEYS) == set(EXPECTED)
    assert len(EXPECTED) == 8


def test_range_defaults_are_the_vendor_config_values():
    """MIN_RANGE / MAX_RANGE unset: the contract's defaults, which are config.yaml's (two-config.yaml
    has min_range 0.4: the dual image is legacy only, the contract runs one sensor)."""
    lidar = rendered(LIVE)["lidars"][0]["lidar"]
    assert (lidar["min_range"], lidar["max_range"]) == (s.DEFAULT_MIN_RANGE, s.DEFAULT_MAX_RANGE) == (0.1, 2000.0)
    assert (VENDOR["lidars"][0]["lidar"]["min_range"], VENDOR["lidars"][0]["lidar"]["max_range"]) == (0.1, 2000.0)
