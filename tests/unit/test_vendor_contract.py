"""Unit tier: the contract against the driver source it relies on, read as text (no ROS, no build).

If a vendor update or a Dockerfile change moves any of these, the contract would silently stop
working; these tests turn that into a failure.
"""

from __future__ import annotations

import re
from pathlib import Path

import yaml

import seyond_env as s

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "src" / "seyond_lidar_ros"
YAML_TOOLS = (PKG / "src" / "driver" / "yaml_tools.hpp").read_text()
ADAPTER = (PKG / "src" / "driver" / "ros2_driver_adapter.hpp").read_text()
DRIVER = (PKG / "src" / "driver" / "driver_lidar.cc").read_text()
CMAKE = (PKG / "CMakeLists.txt").read_text()
VENDOR_CONFIG = yaml.safe_load((PKG / "config" / "config.yaml").read_text())
DOCKERFILE = (REPO / "Dockerfile").read_text()
BUILD = (REPO / "build.bash").read_text()
PY_TYPES = {"bool": bool, "int32_t": int, "uint32_t": int, "double": float, "std::string": str}
BASE = {"METROLLA_DRIVER_CONTRACT": "1", "LIDAR_MODEL": "robin-w", "SENSOR_IP": "172.168.1.10"}


def reads(section: str) -> dict[str, type]:
    pattern = (r'\["' + section + r'"\]\["(\w+)"\]\.as<([\w:]+)>') if section == "lidar" else \
        (r'config_\["common"\]\["(\w+)"\]\.as<([\w:]+)>')
    return {k: PY_TYPES[t] for k, t in re.findall(pattern, YAML_TOOLS)}


def test_every_rendered_key_is_read_by_the_driver_with_that_type():
    doc = yaml.safe_load(s.render(s.parse(BASE)))
    for section, values in (("common", doc["common"]), ("lidar", doc["lidars"][0]["lidar"])):
        known = reads(section)
        for key, value in values.items():
            assert key in known, f"{section}.{key} is not read by yaml_tools.hpp"
            assert isinstance(value, known[key]) and (known[key] is bool or not isinstance(value, bool)), \
                (section, key, value, known[key])


def test_every_key_the_driver_reads_is_rendered():
    """Live renders every key the driver reads except the Metrolla recording keys, which the
    recording render adds (stamp_host_time always, recording_state_file with RECORDING_STATE_FILE)."""
    doc = yaml.safe_load(s.render(s.parse(BASE)))
    assert set(reads("common")) == set(doc["common"])
    assert set(reads("lidar")) == set(doc["lidars"][0]["lidar"]) | {"stamp_host_time", "recording_state_file"}


def test_defaults_are_the_vendor_config_except_the_deliberate_ones():
    doc = yaml.safe_load(s.render(s.parse(BASE)))
    vendor = VENDOR_CONFIG["lidars"][0]["lidar"]
    ours = doc["lidars"][0]["lidar"]
    differ = {k for k in ours if vendor.get(k) != ours[k]}
    # Relative topics (they follow SENSOR_ID; without it they are the vendor's absolute names), and
    # the Metrolla key time_source (absent from the vendor file, where the driver takes "auto" too).
    assert differ == {"packet_topic", "frame_topic", "time_source"}
    assert ours["time_source"] == "auto" and "time_source" not in vendor
    assert 'tmp_config.time_source = lidar_config["lidar"]["time_source"].as<std::string>("auto");' in YAML_TOOLS
    assert vendor["packet_topic"] == "/" + ours["packet_topic"]
    assert vendor["frame_topic"] == "/" + ours["frame_topic"]
    for key, value in VENDOR_CONFIG["common"].items():
        assert doc["common"][key] == value


def test_node_reads_config_path_and_is_named_seyond():
    assert 'make_shared("seyond"' in ADAPTER
    assert re.search(r'get_parameter_or<std::string>\("config_path", yaml_file, ""\)', ADAPTER)
    assert "YamlTools::parseConfig(yaml_file" in ADAPTER
    assert s.NODE_NAME == "seyond"


def test_udp_port_selects_udp_data_and_continue_live_gates_the_start_retry():
    assert re.search(r"if \(param_\.udp_port >= 0\) \{\s*protocol_ = INNO_LIDAR_PROTOCOL_PCS_UDP;", DRIVER)
    assert re.search(r"while \(start_val != 0 && param_\.continue_live && is_running_\);", DRIVER)


def test_clouds_carry_the_time_sources_stamp():
    """The frame stamp is frame_stamp_us(): for a live sensor the time_source's choice between the
    packets' ts_start_us and this host's clock (tests/unit/test_time_source.py), for a recording the
    packets' ts_start_us; then only the Metrolla key stamp_host_time (recording mode) changes it."""
    assert "frame_data.timestamp = frame_stamp_us();" in DRIVER
    assert "frame_start_ts_ = pkt->common.ts_start_us;" in DRIVER
    assert "int64_t ts_ns = frameStampNs(timestamp);" in ADAPTER
    assert "const int64_t recorded_ns = static_cast<int64_t>(timestamp_us * 1000);" in ADAPTER
    assert re.search(r"if \(!lidar_config_\.stamp_host_time\) \{\s*return recorded_ns;", ADAPTER)


def test_host_time_stamps_reanchor_at_a_loop_and_never_go_back():
    """stamp_host_time: the offset is reset when recorded time goes backwards (a loop) or jumps > 1 s,
    and a re-anchored stamp is max(host, last stamp + 1 ms): past bug, a real recording's loop gave
    one step of -0.7 ms (bench3, 2 Dec 2026) because its last cloud was stamped ahead of the host."""
    assert re.search(r"recorded_ns < last_recorded_ns_ \|\|\s*recorded_ns - last_recorded_ns_ > 1000000000LL",
                     ADAPTER)
    assert ("const int64_t anchor_ns = stamp_offset_set_ ? std::max<int64_t>(host_ns, last_out_ns_ + 1000000) "
            ": host_ns;") in ADAPTER
    assert "stamp_offset_ns_ = anchor_ns - recorded_ns;" in ADAPTER
    assert "last_out_ns_ = recorded_ns + stamp_offset_ns_;\n    return last_out_ns_;" in ADAPTER
    assert "stamp_offset_ns_ = host_ns - recorded_ns;" not in ADAPTER
    assert "int64_t last_out_ns_ = 0;" in ADAPTER and "#include <algorithm>" in ADAPTER


def test_image_layout_matches_the_contracts_paths():
    assert "project(seyond)" in CMAKE
    assert re.search(r"install\(TARGETS\s+seyond_node\s+seyond_test\s+DESTINATION lib/\$\{PROJECT_NAME\}", CMAKE)
    assert "WORKDIR /opt/metrolla/seyond" in DOCKERFILE and "COPY . ." in DOCKERFILE
    assert "colcon build\n" in BUILD and "--merge-install" not in BUILD  # install/seyond/...
    assert s.DRIVER_NODE == "/opt/metrolla/seyond/install/seyond/lib/seyond/seyond_node"
    assert "python3 -I docker/seyond_env.py selfcheck" in DOCKERFILE
    assert 'ENTRYPOINT ["entrypoint.sh"]' in DOCKERFILE
    assert 'CMD ["ros2", "launch", "seyond", "start_with_config.py"]' in DOCKERFILE
    assert s.LEGACY_DEFAULT_CMD == ["ros2", "launch", "seyond", "start_with_config.py"]


def test_a_config_the_driver_cannot_parse_exits_0():
    """Pinned because it matters for restart policies: on a YAML parse error seyond_node exits
    with status 0 (restart: on-failure would not restart it). The contract renders YAML that
    always parses (every unit and regression test loads it)."""
    assert re.search(r'ROS_ERROR\("Parse config file failed"\);\s*exit\(0\);', ADAPTER)


# ---------------------------------------------------------------- recording playback (pcap)

SDK = PKG / "src" / "seyond_sdk" / "src"


def sdk(path: str) -> str:
    file = SDK / path
    if not file.is_file():
        import pytest
        pytest.fail("the seyond_sdk submodule is not checked out: ABORT, not a pass")
    return file.read_text()


def test_recording_render_keys_are_read_with_their_types(tmp_path, monkeypatch):
    (tmp_path / "a.pcap").write_bytes(
        (REPO / "tests" / "regression" / "recordings" / "robin-w.pcap").read_bytes())
    monkeypatch.setattr(s, "RECORDINGS_FS_ROOT", str(tmp_path) + "/")
    env = dict(BASE, RECORDING_FILE=s.RECORDINGS_DIR + "a.pcap", RECORDING_FORMAT="pcap",
               RECORDING_STATE_FILE=s.STATE_DIR + "west.json", MIN_RANGE="0.4", MAX_RANGE="150")
    lidar = yaml.safe_load(s.render(s.parse(env)))["lidars"][0]["lidar"]
    known = reads("lidar")
    assert set(known) == set(lidar) | {"time_source"}  # live only: a recording keeps its recorded time
    for key in ("pcap_file", "file_rewind", "packet_rate", "lidar_ip", "udp_port", "recording_state_file",
                "min_range", "max_range"):
        assert isinstance(lidar[key], known[key]) and not isinstance(lidar[key], bool), key
    assert (lidar["min_range"], lidar["max_range"]) == (0.4, 150.0)


def test_pcap_file_selects_pcap_playback_before_live():
    """setup_lidar: pcap_file first (refused with udp_port < 0), then inno_pc_file, then live."""
    assert re.search(r"if \(param_\.pcap_file\.size\(\) > 0\) \{\s*// pcap replay\s*"
                     r"if \(param_\.udp_port < 0\)", DRIVER)
    assert re.search(r"\} else \{\s*// live\s*if \(lidar_live_process\(\) != 0\)", DRIVER)
    start = DRIVER.index("int32_t DriverLidar::pcap_playback_process() {")
    body = DRIVER[start:DRIVER.index("\n}\n", start)]
    assert "param.pcap_param.source_type = SOURCE_PCAP;" in body
    for port in ("data_port", "message_port", "status_port"):
        assert f"param.pcap_param.{port} = param_.udp_port;" in body
    assert "param.pcap_param.play_rate = param_.packet_rate;" in body
    assert "param.pcap_param.rewind = param_.file_rewind;" in body
    assert "inno_lidar_open_ctx(" in body and "inno_lidar_open_live" not in body
    # The path must fit filename[256] (MAX_RECORDING_PATH).
    assert "if (param_.pcap_file.size() >= sizeof(param.pcap_param.filename))" in body
    assert "char filename[256];" in sdk("sdk_common/inno_lidar_packet.h")
    assert s.MAX_RECORDING_PATH == 255


def test_a_pcap_source_opens_no_connection_to_a_sensor():
    """InnoLidarClient(name, ctx) creates LidarClientCommunication (HTTP/TCP to the sensor) only
    for TCP and UDP sources; without it nothing asks a sensor anything (is_live_lidar_)."""
    client = sdk("sdk_client/lidar_client.cpp")
    ctor = client[client.index("InnoLidarClient::InnoLidarClient(const char *name, void *ctx)"):]
    ctor = ctor[:ctor.index("\n}\n")]
    assert re.search(r"if \(p->base_param\.source_type == SOURCE_TCP \|\| p->base_param\.source_type == "
                     r"SOURCE_UDP\) \{\s*comm_ = new LidarClientCommunication", ctor)
    assert "bool InnoLidarClient::is_live_lidar_() const {\n  return comm_ != NULL;" in client
    assert re.search(r"int InnoLidarClient::before_read_start\(void\) \{\s*int ret;\s*if \(is_live_lidar_\(\)\)",
                     client)
    read = sdk("sdk_client/stage_client_read.cpp")
    assert re.search(r"\} else if \(source_ == SOURCE_PCAP\) \{.*?input_ = new PcapInput\(lidar_, ctx\);", read, re.S)


def test_pcap_reader_facts_the_start_up_check_relies_on():
    text = sdk("sdk_client/stage_client_read_pcap.cpp")
    header = sdk("sdk_client/stage_client_read_pcap.h")
    # Header read raw, no magic check; records read into a fixed buffer of caplen bytes.
    assert "fread(reinterpret_cast<char *>(&pcap_header_), 1, sizeof(pcap_header_), pcap_handle_)" in text
    assert "magic" not in text
    assert "static const int UDP_PACKET_MAX_SIZE = 65536;" in header and s.SDK_MAX_CAPLEN == 65536
    assert "char pcap_pkt_data_[UDP_PACKET_MAX_SIZE];" in header
    assert "fread(pcap_pkt_data_, 1, packet_header.caplen, pcap_handle_)" in text
    # The record header: 8 bytes of timestamp nobody reads, then caplen and len (s.PCAP_RECORD).
    assert re.search(r"struct PcapPktHeader \{\s*uint64_t ts;\s*uint32_t caplen;\s*uint32_t len;", header)
    assert "packet_header.ts" not in text and "pcap_header.ts" not in text
    # Only Ethernet and Linux cooked capture; one VLAN tag; IPv4 UDP; port filter on first fragments.
    assert "if (pcap_header_.linktype == DLT_EN10MB)" in text
    assert "} else if (pcap_header_.linktype == DLT_LINUX_SLL) {" in text
    assert 'inno_log_error("pcap datalink not supported");' in text
    assert set(s.LINKTYPES) == {1, 113}
    assert "if (ntohs(vlan->vlan_tci) == ETHERTYPE_IP)" in text
    assert "ntohs(linux_sll->sll_hatype) == ARPHRD_ETHER && ntohs(linux_sll->sll_protocol) == ETHERTYPE_IP" in text
    assert "if (ipptr->version != 4 || ipptr->protocol != IPPROTO_UDP)" in text
    assert re.search(r"if \(dest_port != input_param_\.pcap_param\.data_port && dest_port != "
                     r"input_param_\.pcap_param\.status_port &&\s*dest_port != "
                     r"input_param_\.pcap_param\.message_port\) \{", text)
    # Source address and lidar_ip are not used to filter (lidar_ip may be "").
    assert "lidar_ip_" not in text.replace("lidar_ip_ = input_param_.pcap_param.lidar_ip;", "")


def test_playback_rate_and_rewind_semantics():
    read = sdk("sdk_client/stage_client_read.cpp")
    assert re.search(r"if \(tmp_rate > 100\) \{\s*play_rate_ = 0;\s*play_rate_x_ = tmp_rate / 10000\.0;", read)
    assert "should_elapsed = (last_data_us - first_data_us_) / play_rate_x_;" in read  # packets' own time
    pcap = sdk("sdk_client/stage_client_read_pcap.cpp")
    assert re.search(r"if \(max_file_rewind_ >= 0\) \{\s*if \(play_round_ >= max_file_rewind_ \+ 1\) \{\s*"
                     r"return -3;", pcap)  # -1: for ever; 0: one round
    # A file that cannot be opened returns -1, and the read stage calls read_data again at once.
    assert re.search(r"\} else \{\s*cannot_open_file_ = true;\s*return -1;", pcap)
    assert re.search(r"while \(1\) \{\s*ret = input_->read_data\(\);\s*if \(ret == -3\)", read)


# ---------------------------------------------------------------- the angle table (RECORDING_METADATA)


def callback_body() -> str:
    start = DRIVER.index("int32_t DriverLidar::lidar_data_callback(const InnoDataPacket *pkt) {")
    return DRIVER[start:DRIVER.index("\n}\n", start)]


def test_hv_table_file_is_read_raw_into_the_drivers_table():
    """What RECORDING_METADATA becomes: hv_table_file, read whole by DriverLidar's constructor and
    marked initialised, so the data callback never asks for a table."""
    assert 'tmp_config.hv_table_file = lidar_config["lidar"]["hv_table_file"].as<std::string>("");' in YAML_TOOLS
    ctor = DRIVER[DRIVER.index("DriverLidar::DriverLidar(const LidarConfig& lidar_config) {"):]
    ctor = ctor[:ctor.index("\n}\n")]
    assert "std::ifstream ifs(param_.hv_table_file, std::ios::binary);" in ctor
    assert "ifs.read(anglehv_table_.data(), table_size);" in ctor and "anglehv_table_init_ = true;" in ctor
    assert re.search(r"if \(CHECK_CO_SPHERE_POINTCLOUD_DATA\(pkt->type\) && \(!anglehv_table_init_\)\) \{", callback_body())
    # The converter reads the table at payload + 10 of the file's InnoDataPacket (s.check_hv_table).
    assert re.search(r"inno_lidar_convert_to_xyz_pointcloud2\(\s*pkt, .*?reinterpret_cast<InnoDataPacket \*>\(anglehv_table_\.data\(\)\)\)",
                     DRIVER, re.S)
    api = sdk("sdk_client/inno_lidar_packet_utils_api.cpp")
    assert "reinterpret_cast<const InnoAngleHVTable *>(hvangle_table->payload)->table" in api


def test_a_file_source_never_asks_for_the_table_and_the_failure_is_rate_limited():
    """Past bug (bench3, 2 Dec 2026): a compact recording without a table logged "Get Generic Compact
    Table failed" for every packet (~1,900 lines/s). In pcap mode the SDK cannot answer (no client
    communication: get_anglehv_table returns -1 without a word), so the driver no longer asks, and
    logs the failure once, then at most once per 10 s with a count."""
    body = callback_body()
    assert re.search(r"if \(param_\.pcap_file\.empty\(\) && param_\.inno_pc_file\.empty\(\)\) \{\s*"
                     r"anglehv_table_\.resize\(kInnoAngleHVTableMaxSize\);\s*"
                     r"ret = inno_lidar_get_anglehv_table\(", body)
    assert "table_failures_++;" in body
    assert "if (table_failures_ == 1 || now - table_failure_logged_ >= std::chrono::seconds(10)) {" in body
    assert body.count("Get Generic Compact Table failed") == 1
    assert body.index("table_failure_logged_ = now;") < body.index("Get Generic Compact Table failed")
    header = (PKG / "src" / "driver" / "driver_lidar.h").read_text()
    assert "uint64_t table_failures_{0};" in header
    assert "std::chrono::steady_clock::time_point table_failure_logged_{};" in header
    # What the SDK does when asked without a connection: nothing, quietly (so no retry can help).
    client = sdk("sdk_client/lidar_client.cpp")
    get = client[client.index("int InnoLidarClient::get_anglehv_table(InnoDataPacket *inno_data) {"):]
    get = get[:get.index("\n}\n")]
    assert re.search(r"if \(!anglehv_init_ && is_live_lidar_\(\)\) \{\s*ret = comm_->get_anglehv_table", get)
    assert re.search(r"\} else if \(is_live_lidar_\(\)\) \{\s*inno_log_error", get)


def test_the_sdk_is_given_the_file_table_in_pcap_mode():
    """Without it the SDK's deliver stage allocates 2 MB and asks for a table for every compact packet."""
    deliver = sdk("sdk_client/stage_client_deliver.cpp")
    assert re.search(r"if \(\(CHECK_CO_SPHERE_POINTCLOUD_DATA\(data_packet->type\)\) && !lidar_->anglehv_init_\) \{\s*"
                     r"char \*table = new char\[kInnoAngleHVTableMaxSize\];", deliver)
    client = sdk("sdk_client/lidar_client.cpp")
    assert re.search(r"if \(!anglehv_init_ && !is_live_lidar_\(\)\) \{\s*if \(InnoPacketReader::verify_packet_crc32", client)
    start = DRIVER.index("int32_t DriverLidar::pcap_playback_process() {")
    body = DRIVER[start:DRIVER.index("\n}\n", start)]
    assert body.index("inno_lidar_open_ctx(") < body.index("inno_lidar_set_anglehv_table(lidar_handle_,")
    assert "anglehv_table_.size() <= kInnoAngleHVTableMaxSize &&" in body
    assert "reinterpret_cast<const InnoDataPacket *>(anglehv_table_.data())->common.size == anglehv_table_.size()" in body


def test_table_and_packet_types_are_the_sdks():
    """seyond_env's packet classes and table sizes against inno_lidar_packet.h and the CHECK_ macros."""
    header = sdk("sdk_common/inno_lidar_packet.h")
    utils = sdk("sdk_common/inno_lidar_packet_utils.h")

    def enum(name):
        return int(re.search(rf"\b{name} = (\d+),", header).group(1))

    def macro(name):
        body = re.search(rf"#define {name}\(X\)(.*?)\n\s*\n", utils + "\n\n", re.S).group(1)
        return {enum(n) for n in re.findall(r"X == (\w+)", body)}

    co = macro("CHECK_CO_SPHERE_POINTCLOUD_DATA")
    assert co == set(s.COMPACT_TYPES)
    assert macro("CHECK_SPHERE_POINTCLOUD_DATA") - co == set(s.SPHERE_TYPES)
    assert macro("CHECK_XYZ_POINTCLOUD_DATA") == set(s.XYZ_TYPES)
    assert macro("CHECK_ANGLEHV_TABLE_DATA") == set(s.HV_TABLE_TYPES)
    assert "static const uint16_t kInnoMagicNumberDataPacket = 0x176A;" in header and s.DATA_MAGIC == b"\x6a\x17"
    assert f"kInnoAngleHVTableMaxSize = {s.HV_TABLE_MAX};" in header
    # kPolygonTableSize = ((8192 - -8192) >> 8) + 1 = 65; the table of each model.
    assert "kPolygonMaxAngle = 45 * kInnoAngleUnitPerPiRad / kInnoDegreePerPiRad;" in header
    assert "kEncoderTableShift = 8;" in header and "kPolygonMaxFacets = 4;" in header
    assert "kInnoCompactChannelNumber = INNO_COMPACT_CHANNEL_NUMBER;" in header and "INNO_COMPACT_CHANNEL_NUMBER_BIT 3" in header
    sets = {name: enum(name) for name in ("kInnoRobinWMaxSetNumber", "kInnoRobinELiteMaxSetNumber",
                                          "kInnoRobinE2XMaxSetNumber")}
    sets["kInnoRobinE2MaxSetNumber"] = int(re.search(r"kInnoRobinE2MaxSetNumber = (\d+)", header).group(1))
    for kind, struct_name, setname, compact in (
            (100, "InnoAngleHVTable", "kInnoRobinWMaxSetNumber", "INNO_ROBINW_ITEM_TYPE_COMPACT_POINTCLOUD"),
            (101, "InnoRobinELiteAngleHVTable", "kInnoRobinELiteMaxSetNumber", "INNO_ROBINELITE_ITEM_TYPE_COMPACT_POINTCLOUD"),
            (104, "InnoRobinE2XAngleHVTable", "kInnoRobinE2XMaxSetNumber", "INNO_ROBINE2X_ITEM_TYPE_COMPACT_POINTCLOUD"),
            (105, "InnoRobinE2AngleHVTable", "kInnoRobinE2MaxSetNumber", "INNO_ROBINE2_ITEM_TYPE_COMPACT_POINTCLOUD")):
        body = re.search(rf"DEFINE_INNO_COMPACT_STRUCT\({struct_name}\) \{{(.*?)\}} {struct_name};", header, re.S).group(1)
        assert "InnoAngleHVTableVersion version_number;" in body and "uint64_t id;" in body
        assert f"AngleHV table[kPolygonMaxFacets][kPolygonTableSize][{setname}][kMaxReceiverInSet];" in body
        assert "uint8_t reserved[512];" in body
        assert s.HV_TABLE_TYPES[kind][1] == 2 + 8 + 4 * 65 * sets[setname] * 8 * 4 + 512
        assert s.HV_TABLE_TYPES[kind][2] == enum(compact)
    hb = re.search(r"DEFINE_INNO_COMPACT_STRUCT\(InnoHbAngleHVTable\) \{(.*?)\} InnoHbAngleHVTable;", header, re.S).group(1)
    assert "AngleHV table[kHBVTableSize][kHBHTableSize];" in hb and "kHBHTableSize = 256;" in header and "kHBVTableSize = 192;" in header
    assert s.HV_TABLE_TYPES[103] == ("Hummingbird", 2 + 8 + 192 * 256 * 4 + 512, enum("INNO_HB_ITEM_TYPE_COMPACT_POINTCLOUD"))
    # The table's CRC is the packet CRC (version, then from the size field on), as for data packets.
    packet_utils = sdk("sdk_common/inno_lidar_packet_utils.cpp")
    assert re.search(r"\} else if \(CHECK_ANGLEHV_TABLE_DATA\(pkt\.type\)\) \{\s*if \(!InnoPacketReader::verify_packet_crc32", packet_utils)
    assert "crc = innovusion::InnoUtils::crc32_do(crc, &header->size, header->size - off);" in packet_utils
    # The URL sensor-tool get-hv-table asks.
    assert 'sn = snprintf(url, sizeof(url), "/command/?get_%s", "anglehv_table");' in sdk("sdk_client/lidar_client_communication.cpp")
