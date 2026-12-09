"""sensor-tool's reading code against the answers of a real Robin E1X (9 Dec 2026,
tests/fixtures/sensor_tool/). No sensor is contacted."""

from __future__ import annotations

import json
import types
from pathlib import Path

import sensor_tool

FIXTURES = Path(__file__).resolve().parents[1] / "fixtures" / "sensor_tool"


def fixture(name: str):
    return json.loads((FIXTURES / name).read_text())


class Recorded:
    """Stands in for the Reader: the sensor's recorded answers, read only."""

    def __init__(self) -> None:
        self.reads = fixture("robin-e1x-reads.json")
        self.info = fixture("robin-e1x-get-lidar-info.json")

    def http(self, ip, name, wait=0.0):
        assert name in sensor_tool.HTTP_READS
        value = self.reads["http8010"].get(name)
        return None if value is None else value.strip()

    def lidar_info(self, ip, wait=0.0):
        return self.info

    def command(self, ip, text, wait=0.0):
        assert text in sensor_tool.READ_COMMANDS
        return self.reads["get_i_config_time"] if text == "get_i_config time" else self.reads["tcp8002"][text]


def run_stub():
    return types.SimpleNamespace(warn=lambda text: None)


def test_robin_e1x_identity_with_its_mac():
    identity = sensor_tool.identify(Recorded(), "172.168.1.10")
    assert identity == {"vendor": "seyond", "model": "l", "serial": "522332500015", "mac": "04:c3:e6:40:d0:60",
                        "firmware": "App Version: release-2.3.1-el-lp-lidarapp-rc3.robine-lite-1016"}


def test_robin_e1x_multicast_destination_is_persistent():
    state = sensor_tool.state_of(run_stub(), Recorded(), "172.168.1.10", ("net", "ptp", "dest"))
    assert state["net"]["ip"] == "172.168.1.10" and state["net"]["gateway"] == "172.168.1.1"
    assert state["dest"] == {"ip": "239.1.1.1", "data_port": 9600, "persistent": True, "message_port": 9600, "status_port": 9600}
    ptp = state["ptp"]
    assert (ptp["profile"], ptp["transport"], ptp["time_stamping"], ptp["clock_source"]) == ("1588v2", "UDPv4", 1, "ptp")


def test_a_unicast_destination_is_not_called_persistent():
    reader = Recorded()
    reader.reads["http8010"]["udp_ports_ip"] = "8010,8010,8010,172.168.1.100"
    state = sensor_tool.state_of(run_stub(), reader, "172.168.1.10", ("dest",))
    assert state["dest"]["ip"] == "172.168.1.100" and state["dest"]["persistent"] is False


def test_mac_of_refuses_another_sensors_answer_and_junk():
    info = fixture("robin-e1x-get-lidar-info.json")
    assert sensor_tool.mac_of(info, "522332500015") == "04:c3:e6:40:d0:60"
    assert sensor_tool.mac_of(info, "999") is None
    assert sensor_tool.mac_of({"mfginfo": {"MAC": "nonsense"}}, "x") is None
    assert sensor_tool.mac_of(None, "x") is None
